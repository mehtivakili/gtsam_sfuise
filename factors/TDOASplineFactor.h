#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

#include <boost/optional.hpp>

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/Manifold.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/inference/Key.h>

#include "generated/TDOAResidual_with_jacobians01234567.h"
#include <sym/rot3.h>

namespace ctuwb {

/**
 * TDOASplineFactor
 *
 * Continuous-time cubic cumulative B-spline TDOA factor for GTSAM.
 *
 * Local knot order:
 *   q0,p0 = knot i-2
 *   q1,p1 = knot i-1
 *   q2,p2 = knot i
 *   q3,p3 = knot i+1
 *
 * Residual (dimension 1):
 *   (||p_tag_U - anchorA_U|| - ||p_tag_U - anchorB_U||) - measured_tdoa_m
 *
 * T_U_W convention:
 *   T_U_W.transformFrom(p_W) returns p_U.
 */
class TDOASplineFactor : public gtsam::NoiseModelFactor {
 public:
  using Base = gtsam::NoiseModelFactor;

  TDOASplineFactor(
      gtsam::Key q0_key,
      gtsam::Key p0_key,
      gtsam::Key q1_key,
      gtsam::Key p1_key,
      gtsam::Key q2_key,
      gtsam::Key p2_key,
      gtsam::Key q3_key,
      gtsam::Key p3_key,
      double u,
      double measured_tdoa_m,
      const gtsam::Point3& anchorA_U,
      const gtsam::Point3& anchorB_U,
      const gtsam::Point3& tag_in_imu,
      const gtsam::Pose3& T_U_W,
      const gtsam::SharedNoiseModel& noise_model)
      : Base(noise_model, gtsam::KeyVector{
                              q0_key, p0_key,
                              q1_key, p1_key,
                              q2_key, p2_key,
                              q3_key, p3_key}),
        u_(u),
        measured_tdoa_m_(measured_tdoa_m),
        anchorA_U_(anchorA_U),
        anchorB_U_(anchorB_U),
        tag_in_imu_(tag_in_imu),
        T_U_W_(T_U_W),
        use_analytic_jacobian_(true) {
    if (u_ < 0.0 || u_ >= 1.0) {
      throw std::runtime_error("TDOASplineFactor: u must be in [0, 1).");
    }
  }

  ~TDOASplineFactor() override = default;

  void setUseAnalyticJacobian(bool use_analytic) {
    use_analytic_jacobian_ = use_analytic;
  }

  gtsam::Vector unwhitenedError(
      const gtsam::Values& values,
      gtsam::OptionalMatrixVecType H = nullptr) const override {
    const gtsam::KeyVector& ks = this->keys();

    const gtsam::Rot3 R0 = values.at<gtsam::Rot3>(ks[0]);
    const gtsam::Point3 p0 = values.at<gtsam::Point3>(ks[1]);
    const gtsam::Rot3 R1 = values.at<gtsam::Rot3>(ks[2]);
    const gtsam::Point3 p1 = values.at<gtsam::Point3>(ks[3]);
    const gtsam::Rot3 R2 = values.at<gtsam::Rot3>(ks[4]);
    const gtsam::Point3 p2 = values.at<gtsam::Point3>(ks[5]);
    const gtsam::Rot3 R3 = values.at<gtsam::Rot3>(ks[6]);
    const gtsam::Point3 p3 = values.at<gtsam::Point3>(ks[7]);

    if (use_analytic_jacobian_ && H) {
      H->resize(8);

      sym::Rot3d sym_R0(R0.toQuaternion().coeffs());
      sym::Rot3d sym_R1(R1.toQuaternion().coeffs());
      sym::Rot3d sym_R2(R2.toQuaternion().coeffs());
      sym::Rot3d sym_R3(R3.toQuaternion().coeffs());

      Eigen::Matrix<double, 1, 3> J_R0, J_p0, J_R1, J_p1, J_R2, J_p2, J_R3, J_p3;

      Eigen::Matrix<double, 1, 1> res = sym::TdoaresidualWithJacobians01234567<double>(
          sym_R0, p0,
          sym_R1, p1,
          sym_R2, p2,
          sym_R3, p3,
          tag_in_imu_, anchorA_U_, anchorB_U_, measured_tdoa_m_, u_, 1e-9,
          &J_R0, &J_p0, &J_R1, &J_p1, &J_R2, &J_p2, &J_R3, &J_p3
      );

      (*H)[0] = J_R0;
      (*H)[1] = J_p0;
      (*H)[2] = J_R1;
      (*H)[3] = J_p1;
      (*H)[4] = J_R2;
      (*H)[5] = J_p2;
      (*H)[6] = J_R3;
      (*H)[7] = J_p3;

      gtsam::Vector e(1);
      e(0) = res(0, 0);
      return e;
    }

    const double r = residual(R0, p0, R1, p1, R2, p2, R3, p3);

    if (H) {
      H->resize(8);

      constexpr double eps_rot = 1e-6;
      constexpr double eps_pos = 1e-6;

      (*H)[0] = numericalJacobianRot(0, R0, p0, R1, p1, R2, p2, R3, p3, eps_rot);
      (*H)[1] = numericalJacobianPos(0, R0, p0, R1, p1, R2, p2, R3, p3, eps_pos);

      (*H)[2] = numericalJacobianRot(1, R0, p0, R1, p1, R2, p2, R3, p3, eps_rot);
      (*H)[3] = numericalJacobianPos(1, R0, p0, R1, p1, R2, p2, R3, p3, eps_pos);

      (*H)[4] = numericalJacobianRot(2, R0, p0, R1, p1, R2, p2, R3, p3, eps_rot);
      (*H)[5] = numericalJacobianPos(2, R0, p0, R1, p1, R2, p2, R3, p3, eps_pos);

      (*H)[6] = numericalJacobianRot(3, R0, p0, R1, p1, R2, p2, R3, p3, eps_rot);
      (*H)[7] = numericalJacobianPos(3, R0, p0, R1, p1, R2, p2, R3, p3, eps_pos);
    }

    gtsam::Vector e(1);
    e(0) = r;
    return e;
  }

 private:
  bool use_analytic_jacobian_;
  double u_;
  double measured_tdoa_m_;

  gtsam::Point3 anchorA_U_;
  gtsam::Point3 anchorB_U_;
  gtsam::Point3 tag_in_imu_;

  /**
   * Transform from world frame W to UWB frame U.
   * T_U_W.transformFrom(p_W) = p_U.
   */
  gtsam::Pose3 T_U_W_;

  static gtsam::Vector3 lambda(double u) {
    const double u2 = u * u;
    const double u3 = u2 * u;

    gtsam::Vector3 l;
    l << (5.0 + 3.0 * u - 3.0 * u2 + u3) / 6.0,
         (1.0 + 3.0 * u + 3.0 * u2 - 2.0 * u3) / 6.0,
         u3 / 6.0;
    return l;
  }

  static gtsam::Rot3 retractRot(const gtsam::Rot3& R,
                                const gtsam::Vector3& dtheta) {
    return gtsam::traits<gtsam::Rot3>::Retract(R, dtheta);
  }

  static gtsam::Point3 retractPoint(const gtsam::Point3& p,
                                    const gtsam::Vector3& dp) {
    return p + dp;
  }

  gtsam::Rot3 interpolateRotation(
      const gtsam::Rot3& R0,
      const gtsam::Rot3& R1,
      const gtsam::Rot3& R2,
      const gtsam::Rot3& R3) const {
    const gtsam::Vector3 l = lambda(u_);

    const gtsam::Vector3 d1 = gtsam::Rot3::Logmap(R0.inverse().compose(R1));
    const gtsam::Vector3 d2 = gtsam::Rot3::Logmap(R1.inverse().compose(R2));
    const gtsam::Vector3 d3 = gtsam::Rot3::Logmap(R2.inverse().compose(R3));

    return R0
        .compose(gtsam::Rot3::Expmap(l(0) * d1))
        .compose(gtsam::Rot3::Expmap(l(1) * d2))
        .compose(gtsam::Rot3::Expmap(l(2) * d3));
  }

  gtsam::Point3 interpolatePosition(
      const gtsam::Point3& p0,
      const gtsam::Point3& p1,
      const gtsam::Point3& p2,
      const gtsam::Point3& p3) const {
    const gtsam::Vector3 l = lambda(u_);

    return p0
         + l(0) * (p1 - p0)
         + l(1) * (p2 - p1)
         + l(2) * (p3 - p2);
  }

  double residual(
      const gtsam::Rot3& R0,
      const gtsam::Point3& p0,
      const gtsam::Rot3& R1,
      const gtsam::Point3& p1,
      const gtsam::Rot3& R2,
      const gtsam::Point3& p2,
      const gtsam::Rot3& R3,
      const gtsam::Point3& p3) const {
    const gtsam::Rot3 R_W_I = interpolateRotation(R0, R1, R2, R3);
    const gtsam::Point3 p_W_I = interpolatePosition(p0, p1, p2, p3);

    const gtsam::Point3 p_tag_W = p_W_I + R_W_I.rotate(tag_in_imu_);
    const gtsam::Point3 p_tag_U = T_U_W_.transformFrom(p_tag_W);

    const double rangeA = (p_tag_U - anchorA_U_).norm();
    const double rangeB = (p_tag_U - anchorB_U_).norm();

    // The dataset measures TDOA as rangeB - rangeA
    return (rangeB - rangeA) - measured_tdoa_m_;
  }

  gtsam::Matrix numericalJacobianRot(
      int rot_index,
      const gtsam::Rot3& R0,
      const gtsam::Point3& p0,
      const gtsam::Rot3& R1,
      const gtsam::Point3& p1,
      const gtsam::Rot3& R2,
      const gtsam::Point3& p2,
      const gtsam::Rot3& R3,
      const gtsam::Point3& p3,
      double eps) const {
    gtsam::Matrix J(1, 3);

    for (int c = 0; c < 3; ++c) {
      gtsam::Vector3 d = gtsam::Vector3::Zero();
      d(c) = eps;

      gtsam::Rot3 Rp0 = R0;
      gtsam::Rot3 Rp1 = R1;
      gtsam::Rot3 Rp2 = R2;
      gtsam::Rot3 Rp3 = R3;

      gtsam::Rot3 Rm0 = R0;
      gtsam::Rot3 Rm1 = R1;
      gtsam::Rot3 Rm2 = R2;
      gtsam::Rot3 Rm3 = R3;

      if (rot_index == 0) {
        Rp0 = retractRot(R0, d);
        Rm0 = retractRot(R0, -d);
      } else if (rot_index == 1) {
        Rp1 = retractRot(R1, d);
        Rm1 = retractRot(R1, -d);
      } else if (rot_index == 2) {
        Rp2 = retractRot(R2, d);
        Rm2 = retractRot(R2, -d);
      } else if (rot_index == 3) {
        Rp3 = retractRot(R3, d);
        Rm3 = retractRot(R3, -d);
      }

      const double rp = residual(Rp0, p0, Rp1, p1, Rp2, p2, Rp3, p3);
      const double rm = residual(Rm0, p0, Rm1, p1, Rm2, p2, Rm3, p3);

      J(0, c) = (rp - rm) / (2.0 * eps);
    }

    return J;
  }

  gtsam::Matrix numericalJacobianPos(
      int pos_index,
      const gtsam::Rot3& R0,
      const gtsam::Point3& p0,
      const gtsam::Rot3& R1,
      const gtsam::Point3& p1,
      const gtsam::Rot3& R2,
      const gtsam::Point3& p2,
      const gtsam::Rot3& R3,
      const gtsam::Point3& p3,
      double eps) const {
    gtsam::Matrix J(1, 3);

    for (int c = 0; c < 3; ++c) {
      gtsam::Vector3 d = gtsam::Vector3::Zero();
      d(c) = eps;

      gtsam::Point3 pp0 = p0;
      gtsam::Point3 pp1 = p1;
      gtsam::Point3 pp2 = p2;
      gtsam::Point3 pp3 = p3;

      gtsam::Point3 pm0 = p0;
      gtsam::Point3 pm1 = p1;
      gtsam::Point3 pm2 = p2;
      gtsam::Point3 pm3 = p3;

      if (pos_index == 0) {
        pp0 = retractPoint(p0, d);
        pm0 = retractPoint(p0, -d);
      } else if (pos_index == 1) {
        pp1 = retractPoint(p1, d);
        pm1 = retractPoint(p1, -d);
      } else if (pos_index == 2) {
        pp2 = retractPoint(p2, d);
        pm2 = retractPoint(p2, -d);
      } else if (pos_index == 3) {
        pp3 = retractPoint(p3, d);
        pm3 = retractPoint(p3, -d);
      }

      const double rp = residual(R0, pp0, R1, pp1, R2, pp2, R3, pp3);
      const double rm = residual(R0, pm0, R1, pm1, R2, pm2, R3, pm3);

      J(0, c) = (rp - rm) / (2.0 * eps);
    }

    return J;
  }
};

}  // namespace ctuwb