/**
 * gtsam_sfuise — Continuous-time B-spline IMU + TDOA fusion using GTSAM.
 *
 * Reads real data from:
 *   - anchor_const1_survey.txt  (8 UWB anchor positions)
 *   - const1/const1-trial1-tdoa2.csv (interleaved TDOA + IMU + ground-truth)
 *
 * Builds a cubic cumulative B-spline trajectory and jointly optimizes
 * IMU residuals (accel + gyro + bias smoothness) and TDOA range-difference
 * residuals using Levenberg-Marquardt.
 */

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <map>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <limits>

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtParams.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Point3.h>

#include "factors/IMUSplineFactor.h"
#include "factors/TDOASplineFactor.h"

using gtsam::symbol_shorthand::R;  // Rot3 knot
using gtsam::symbol_shorthand::P;  // Point3 knot
using gtsam::symbol_shorthand::B;  // Vector6 bias knot: [ba, bg]

// ============================================================================
// Data structures
// ============================================================================

struct ImuSample {
  double t = 0.0;
  gtsam::Vector3 acc = gtsam::Vector3::Zero();   // in m/s^2
  gtsam::Vector3 gyro = gtsam::Vector3::Zero();  // in rad/s
};

struct TdoaSample {
  double t = 0.0;
  int idA = 0;
  int idB = 0;
  double value_m = 0.0;
};

struct PoseSample {
  double t = 0.0;
  gtsam::Point3 position = gtsam::Point3(0, 0, 0);
  gtsam::Rot3 rotation = gtsam::Rot3::Identity();
};

// ============================================================================
// Parsers
// ============================================================================

/**
 * Parse anchor_const1_survey.txt
 * Format per line: an<id>_p,x,y,z  or  an<id>_quat,qx,qy,qz,qw
 * We only need the positions (an*_p lines).
 */
static std::map<int, gtsam::Point3> parseAnchors(const std::string& filepath) {
  std::map<int, gtsam::Point3> anchors;
  std::ifstream file(filepath);
  if (!file.is_open()) {
    throw std::runtime_error("Cannot open anchor file: " + filepath);
  }

  std::string line;
  while (std::getline(file, line)) {
    if (line.empty()) continue;

    // Only process position lines (an*_p)
    if (line.find("_p,") == std::string::npos) continue;

    // Parse: an<id>_p,x,y,z
    std::stringstream ss(line);
    std::string label;
    std::getline(ss, label, ',');

    // Extract anchor id from label like "an0_p"
    int id = -1;
    if (label.size() >= 4 && label.substr(0, 2) == "an") {
      size_t underscore = label.find('_');
      if (underscore != std::string::npos) {
        id = std::stoi(label.substr(2, underscore - 2));
      }
    }
    if (id < 0) continue;

    double x, y, z;
    char comma;
    ss >> x >> comma >> y >> comma >> z;

    anchors[id] = gtsam::Point3(x, y, z);
  }

  return anchors;
}

/**
 * Parse const1-trial1-tdoa2.csv
 *
 * Columns:
 *   t_tdoa,idA,idB,tdoa_meas,
 *   t_acc,acc_x,acc_y,acc_z,
 *   t_gyro,gyro_x,gyro_y,gyro_z,
 *   t_tof,tof,t_flow,deltaX,deltaY,
 *   t_baro,baro,
 *   t_pose,pose_x,pose_y,pose_z,pose_qx,pose_qy,pose_qz,pose_qw
 *
 * Not all fields are populated on every row.
 * TDOA rows have t_tdoa populated.
 * IMU (accel) rows have t_acc populated.
 * IMU (gyro) rows have t_gyro populated (sometimes without t_acc/t_tdoa).
 * Pose rows have t_pose populated.
 */
static void parseCSV(
    const std::string& filepath,
    double t_start,
    double t_end,
    std::vector<ImuSample>& imu_samples,
    std::vector<TdoaSample>& tdoa_samples,
    std::vector<PoseSample>& pose_samples) {

  std::ifstream file(filepath);
  if (!file.is_open()) {
    throw std::runtime_error("Cannot open CSV file: " + filepath);
  }

  std::string header;
  std::getline(file, header);  // skip header

  std::string line;
  while (std::getline(file, line)) {
    if (line.empty()) continue;

    // Tokenize by comma
    std::vector<std::string> tokens;
    std::stringstream ss(line);
    std::string token;
    while (std::getline(ss, token, ',')) {
      tokens.push_back(token);
    }

    // Ensure enough columns (we expect 27 columns)
    while (tokens.size() < 27) tokens.push_back("");

    // --- TDOA ---
    if (!tokens[0].empty()) {
      try {
        double t_tdoa = std::stod(tokens[0]);
        if (t_tdoa >= t_start && t_tdoa <= t_end) {
          TdoaSample s;
          s.t = t_tdoa;
          s.idA = static_cast<int>(std::stod(tokens[1]));
          s.idB = static_cast<int>(std::stod(tokens[2]));
          s.value_m = std::stod(tokens[3]);
          tdoa_samples.push_back(s);
        }
      } catch (...) {}
    }

    // --- Accelerometer ---
    // acc is in g-units in the CSV (acc_z ≈ 1.0), convert to m/s^2
    if (!tokens[4].empty()) {
      try {
        double t_acc = std::stod(tokens[4]);
        if (t_acc >= t_start && t_acc <= t_end) {
          ImuSample s;
          s.t = t_acc;
          // Convert from g to m/s^2
          s.acc(0) = std::stod(tokens[5]) * 9.81;
          s.acc(1) = std::stod(tokens[6]) * 9.81;
          s.acc(2) = std::stod(tokens[7]) * 9.81;

          // Try to pair with gyro from the same row
          if (!tokens[8].empty()) {
            double t_gyro = std::stod(tokens[8]);
            // If gyro timestamp is close to acc timestamp, use it
            if (std::abs(t_gyro - t_acc) < 0.002) {
              s.gyro(0) = std::stod(tokens[9]) * M_PI / 180.0;
              s.gyro(1) = std::stod(tokens[10]) * M_PI / 180.0;
              s.gyro(2) = std::stod(tokens[11]) * M_PI / 180.0;
            }
          }
          imu_samples.push_back(s);
        }
      } catch (...) {}
    }

    // --- Ground-truth pose ---
    if (!tokens[19].empty()) {
      try {
        double t_pose = std::stod(tokens[19]);
        if (t_pose >= t_start && t_pose <= t_end) {
          PoseSample ps;
          ps.t = t_pose;
          double px = std::stod(tokens[20]);
          double py = std::stod(tokens[21]);
          double pz = std::stod(tokens[22]);
          ps.position = gtsam::Point3(px, py, pz);

          double qx = std::stod(tokens[23]);
          double qy = std::stod(tokens[24]);
          double qz = std::stod(tokens[25]);
          double qw = std::stod(tokens[26]);
          ps.rotation = gtsam::Rot3::Quaternion(qw, qx, qy, qz);

          pose_samples.push_back(ps);
        }
      } catch (...) {}
    }
  }
}

// ============================================================================
// Spline helpers
// ============================================================================

static bool computeSplineIndexAndU(
    double t,
    double first_knot_time,
    double knot_dt,
    int num_knots,
    int* i,
    double* u) {
  const double s = (t - first_knot_time) / knot_dt;
  const int idx = static_cast<int>(std::floor(s));
  const double uu = s - static_cast<double>(idx);

  // Cubic cumulative spline uses knots i-2, i-1, i, i+1.
  if (idx < 2 || idx + 1 >= num_knots) {
    return false;
  }
  if (uu < 0.0 || uu >= 1.0) {
    return false;
  }

  *i = idx;
  *u = uu;
  return true;
}

/**
 * Find the closest pose sample to a given time for initializing a knot.
 */
static PoseSample findClosestPose(
    const std::vector<PoseSample>& poses,
    double t) {
  PoseSample best;
  double best_dt = std::numeric_limits<double>::max();
  for (const auto& ps : poses) {
    double dt = std::abs(ps.t - t);
    if (dt < best_dt) {
      best_dt = dt;
      best = ps;
    }
  }
  return best;
}

// ============================================================================
// Main
// ============================================================================

int main(int argc, char** argv) {
  try {
    // -----------------------------------------------------------------
    // Configuration
    // -----------------------------------------------------------------
    const std::string anchor_file = "anchor_const1_survey.txt";
    const std::string csv_file = "const1/const1-trial1-tdoa2.csv";

    // Process the whole dataset (approx 141.5 seconds)
    const double t_process_start = 0.0;
    const double t_process_duration = 142.0;  // seconds
    const double t_process_end = t_process_start + t_process_duration;

    const double knot_dt = 0.1;    // 10 Hz knots, SFUISE-style
    const int num_knots = static_cast<int>(t_process_duration / knot_dt) + 3;
    // Extra knots for boundary support

    const double first_knot_time = t_process_start;

    // Gravity in world frame (NED or ENU depends on dataset).
    // Since acc_z ≈ 1g and we convert to m/s^2, gravity is [0,0,9.81].
    gtsam::Vector3 gravity_W;
    gravity_W << 0.0, 0.0, 9.81;

    // Tag offset in IMU body frame (no calibration data, assume zero)
    const gtsam::Point3 tag_in_imu(0.0, 0.0, 0.0);

    // Transform from world frame to UWB anchor frame.
    // Anchors appear to be in the same frame, so use identity.
    const gtsam::Pose3 T_U_W(gtsam::Rot3::Identity(), gtsam::Point3(0, 0, 0));

    // IMU downsampling: use every Nth IMU sample
    const int imu_downsample = 5;  // ~200 Hz from ~1000 Hz

    // -----------------------------------------------------------------
    // Parse data
    // -----------------------------------------------------------------
    std::cout << "Parsing anchor positions..." << std::endl;
    std::map<int, gtsam::Point3> anchors = parseAnchors(anchor_file);
    std::cout << "  Loaded " << anchors.size() << " anchors." << std::endl;
    for (const auto& kv : anchors) {
      std::cout << "  Anchor " << kv.first << ": ["
                << kv.second.x() << ", " << kv.second.y() << ", "
                << kv.second.z() << "]" << std::endl;
    }

    std::cout << "Parsing CSV data [" << t_process_start << "s, "
              << t_process_end << "s]..." << std::endl;

    std::vector<ImuSample> imu_samples;
    std::vector<TdoaSample> tdoa_samples;
    std::vector<PoseSample> pose_samples;
    parseCSV(csv_file, t_process_start, t_process_end,
             imu_samples, tdoa_samples, pose_samples);

    std::cout << "  IMU samples: " << imu_samples.size() << std::endl;
    std::cout << "  TDOA samples: " << tdoa_samples.size() << std::endl;
    std::cout << "  Pose samples: " << pose_samples.size() << std::endl;

    if (imu_samples.empty()) {
      std::cerr << "ERROR: No IMU samples found in time range!" << std::endl;
      return 1;
    }

    // Downsample IMU
    std::vector<ImuSample> imu_ds;
    for (size_t idx = 0; idx < imu_samples.size(); idx += imu_downsample) {
      imu_ds.push_back(imu_samples[idx]);
    }
    std::cout << "  IMU after downsampling (1/" << imu_downsample
              << "): " << imu_ds.size() << std::endl;

    // -----------------------------------------------------------------
    // Build factor graph
    // -----------------------------------------------------------------
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values initial;

    // -----------------------------------------------------------------
    // Initialize spline knots from ground-truth poses
    // -----------------------------------------------------------------
    std::cout << "Initializing " << num_knots << " spline knots..." << std::endl;
    for (int k = 0; k < num_knots; ++k) {
      double t_knot = first_knot_time + k * knot_dt;

      if (!pose_samples.empty()) {
        PoseSample ps = findClosestPose(pose_samples, t_knot);
        initial.insert(R(k), ps.rotation);
        initial.insert(P(k), ps.position);
      } else {
        initial.insert(R(k), gtsam::Rot3::Identity());
        initial.insert(P(k), gtsam::Point3(0, 0, 0));
      }

      gtsam::Vector bias = gtsam::Vector::Zero(6);
      initial.insert(B(k), bias);
    }

    // -----------------------------------------------------------------
    // Priors / gauge fixing
    // -----------------------------------------------------------------
    auto rot_prior_noise = gtsam::noiseModel::Isotropic::Sigma(3, 1e-2);
    auto pos_prior_noise = gtsam::noiseModel::Isotropic::Sigma(3, 1e-2);
    auto bias_prior_noise = gtsam::noiseModel::Isotropic::Sigma(6, 1e-2);

    // Anchor the first 3 knots strongly for boundary support
    for (int k = 0; k < 3; ++k) {
      gtsam::Rot3 r_init = initial.at<gtsam::Rot3>(R(k));
      gtsam::Point3 p_init = initial.at<gtsam::Point3>(P(k));
      gtsam::Vector b_init = initial.at<gtsam::Vector>(B(k));

      graph.emplace_shared<gtsam::PriorFactor<gtsam::Rot3>>(R(k), r_init, rot_prior_noise);
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Point3>>(P(k), p_init, pos_prior_noise);
      graph.emplace_shared<gtsam::PriorFactor<gtsam::Vector>>(B(k), b_init, bias_prior_noise);
    }

    // -----------------------------------------------------------------
    // IMU spline factors
    // -----------------------------------------------------------------
    const double sigma_acc = 0.357;      // sqrt(1 / 7.8483)
    const double sigma_gyro = 0.190;     // sqrt(1 / 27.5646)
    const double sigma_ba_dot = 0.044;   // sqrt(1 / 514.9887)
    const double sigma_bg_dot = 0.018;   // sqrt(1 / 2950.6680)

    gtsam::Vector imu_sigmas(12);
    imu_sigmas.segment<3>(0).setConstant(sigma_acc);
    imu_sigmas.segment<3>(3).setConstant(sigma_gyro);
    imu_sigmas.segment<3>(6).setConstant(sigma_ba_dot);
    imu_sigmas.segment<3>(9).setConstant(sigma_bg_dot);
    auto imu_noise = gtsam::noiseModel::Diagonal::Sigmas(imu_sigmas);

    int imu_factor_count = 0;
    double max_imu_error = 0;
    int max_imu_idx = -1;
    for (const auto& sample : imu_ds) {
      int i = 0;
      double u = 0.0;
      if (!computeSplineIndexAndU(sample.t, first_knot_time, knot_dt,
                                   num_knots, &i, &u)) {
        continue;
      }

      graph.emplace_shared<ctuwb::IMUSplineFactor>(
          R(i - 2), P(i - 2), B(i - 2),
          R(i - 1), P(i - 1), B(i - 1),
          R(i),     P(i),     B(i),
          R(i + 1), P(i + 1), B(i + 1),
          u,
          knot_dt,
          sample.acc,
          sample.gyro,
          gravity_W,
          imu_noise);

      auto first_imu_factor = std::dynamic_pointer_cast<gtsam::NoiseModelFactor>(graph.back());
      if (first_imu_factor) {
          double err = first_imu_factor->error(initial);
          if (err > max_imu_error) {
              max_imu_error = err;
              max_imu_idx = imu_factor_count;
          }
          if (err > 1000.0) {
              std::cout << "HUGE ERROR FOUND! Factor index: " << imu_factor_count << " Error: " << err << std::endl;
              std::cout << "  sample.t: " << sample.t << " i: " << i << " u: " << u << std::endl;
              std::cout << "  acc: " << sample.acc.transpose() << " gyro: " << sample.gyro.transpose() << std::endl;
              std::cout << "  unwhitened: " << first_imu_factor->unwhitenedError(initial).transpose() << std::endl;
          }
      }
      ++imu_factor_count;
    }

    std::cout << "Max IMU Factor Error: " << max_imu_error << " at index " << max_imu_idx << std::endl;
    std::cout << "Error after IMU factors: " << graph.error(initial) << std::endl;

    // -----------------------------------------------------------------
    // TDOA spline factors
    // -----------------------------------------------------------------
    auto tdoa_noise = gtsam::noiseModel::Isotropic::Sigma(1, 0.15);

    int tdoa_factor_count = 0;
    int tdoa_skipped_anchor = 0;
    for (const auto& sample : tdoa_samples) {
      int i = 0;
      double u = 0.0;
      if (!computeSplineIndexAndU(sample.t, first_knot_time, knot_dt,
                                   num_knots, &i, &u)) {
        continue;
      }

      // Look up anchor positions
      auto itA = anchors.find(sample.idA);
      auto itB = anchors.find(sample.idB);
      if (itA == anchors.end() || itB == anchors.end()) {
        ++tdoa_skipped_anchor;
        continue;
      }

      graph.emplace_shared<ctuwb::TDOASplineFactor>(
          R(i - 2), P(i - 2),
          R(i - 1), P(i - 1),
          R(i),     P(i),
          R(i + 1), P(i + 1),
          u,
          sample.value_m,
          itA->second,
          itB->second,
          tag_in_imu,
          T_U_W,
          tdoa_noise);
      ++tdoa_factor_count;
    }

    std::cout << "Error after TDOA factors: " << graph.error(initial) << std::endl;

    // -----------------------------------------------------------------
    // Summary before optimization
    // -----------------------------------------------------------------
    std::cout << "\n=== Graph Summary ===" << std::endl;
    std::cout << "Number of knots: " << num_knots << std::endl;
    std::cout << "Number of IMU factors: " << imu_factor_count << std::endl;
    std::cout << "Number of TDOA factors: " << tdoa_factor_count << std::endl;
    if (tdoa_skipped_anchor > 0) {
      std::cout << "TDOA skipped (unknown anchor): " << tdoa_skipped_anchor << std::endl;
    }
    std::cout << "Total factors in graph: " << graph.size() << std::endl;

    double initial_error = graph.error(initial);
    std::cout << "Initial error: " << initial_error << std::endl;

    // -----------------------------------------------------------------
    // Optimize
    // -----------------------------------------------------------------
    bool use_isam2 = true;
    gtsam::Values result;

    if (use_isam2) {
      std::cout << "\n=== Running iSAM2 (Batch mode) ===" << std::endl;
      gtsam::ISAM2Params parameters;
      parameters.relinearizeThreshold = 0.1;
      parameters.relinearizeSkip = 1;
      gtsam::ISAM2 isam(parameters);
      
      // Update iSAM2 with the full graph and initial values
      isam.update(graph, initial);
      
      // Perform a few extra update steps to ensure convergence like a batch solver
      isam.update();
      isam.update();
      
      result = isam.calculateEstimate();
    } else {
      std::cout << "\n=== Running Levenberg-Marquardt ===" << std::endl;
      gtsam::LevenbergMarquardtParams params;
      params.setVerbosityLM("SUMMARY");
      params.setMaxIterations(50);
      params.setRelativeErrorTol(1e-5);
      params.setAbsoluteErrorTol(1e-5);

      gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, params);
      result = optimizer.optimize();
    }

    double final_error = graph.error(result);
    std::cout << "\nFinal error: " << final_error << std::endl;
    std::cout << "Error reduction: " << (1.0 - final_error / initial_error) * 100.0
              << "%" << std::endl;

    // -----------------------------------------------------------------
    // Print optimized knots & compare with ground truth, and write CSV
    // -----------------------------------------------------------------
    std::cout << "\n=== Optimized Knots ===" << std::endl;
    std::cout << "knot | time    | opt_x     opt_y     opt_z    | "
              << "gt_x      gt_y      gt_z     | error_m" << std::endl;
    std::cout << std::string(95, '-') << std::endl;

    std::ofstream out_csv("optimized_trajectory.csv");
    if (out_csv.is_open()) {
      out_csv << "row_count,time,x,y,z,qw,qx,qy,qz\n";
    }

    for (int k = 0; k < num_knots; ++k) {
      double t_knot = first_knot_time + k * knot_dt;
      const gtsam::Point3 p = result.at<gtsam::Point3>(P(k));
      const gtsam::Rot3 rot = result.at<gtsam::Rot3>(R(k));
      const gtsam::Vector b = result.at<gtsam::Vector>(B(k));

      // Output to CSV
      if (out_csv.is_open()) {
        auto q = rot.toQuaternion();
        out_csv << k << ","
                << t_knot << ","
                << p.x() << "," << p.y() << "," << p.z() << ","
                << q.w() << "," << q.x() << "," << q.y() << "," << q.z() << "\n";
      }

      // Find closest ground-truth pose
      PoseSample gt = findClosestPose(pose_samples, t_knot);
      double pos_error = (p - gt.position).norm();

      char buf[256];
      snprintf(buf, sizeof(buf),
               "%4d | %6.2f  | %8.4f %8.4f %8.4f | %8.4f %8.4f %8.4f | %7.4f",
               k, t_knot,
               p.x(), p.y(), p.z(),
               gt.position.x(), gt.position.y(), gt.position.z(),
               pos_error);
      std::cout << buf << std::endl;
    }
    
    if (out_csv.is_open()) {
      out_csv.close();
      std::cout << "Saved trajectory to optimized_trajectory.csv" << std::endl;
    }

    // Print bias summary for first and last knot
    std::cout << "\n=== Bias Estimates ===" << std::endl;
    for (int k : {0, num_knots / 2, num_knots - 1}) {
      const gtsam::Vector b = result.at<gtsam::Vector>(B(k));
      std::cout << "knot " << k
                << " ba = [" << b(0) << ", " << b(1) << ", " << b(2) << "]"
                << " bg = [" << b(3) << ", " << b(4) << ", " << b(5) << "]"
                << std::endl;
    }

    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Exception: " << e.what() << std::endl;
    return 1;
  }
}
