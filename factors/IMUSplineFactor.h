#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <boost/optional.hpp>

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/Manifold.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/inference/Key.h>

#include "generated/IMUResidual_with_jacobians01234567891011.h"
#include <sym/rot3.h>

namespace ctuwb {

/**
 * IMUSplineFactor
 *
 * Prototype continuous-time cubic cumulative B-spline IMU factor for GTSAM.
 *
 * State keys per spline knot:
 *   R(k): gtsam::Rot3
 *   P(k): gtsam::Point3
 *   B(k): gtsam::Vector(6), ordered as [ba_x, ba_y, ba_z, bg_x, bg_y, bg_z]
 *
 * The factor connects four spline knots:
 *   knot i-2, knot i-1, knot i, knot i+1
 *
 * Residual dimension = 12:
 *   r_acc  = R(t)^T * (p_ddot(t) + gravity_W) + ba(t) - acc_meas
 *   r_gyro = omega_body(t) + bg(t) - gyro_meas
 *   r_bdot = b_dot(t)
 *
 * Notes:
 *   1. This first version uses numerical Jacobians.
 *   2. Angular velocity is computed numerically from R(t).
 *   3. Later, replace omega and Jacobians with analytic quaternion/SO(3) spline derivatives.
 */
class IMUSplineFactor : public gtsam::NoiseModelFactor {
 public:
  using Base = gtsam::NoiseModelFactor;

  IMUSplineFactor(
      gtsam::Key R0_key,
      gtsam::Key P0_key,
      gtsam::Key B0_key,
      gtsam::Key R1_key,
      gtsam::Key P1_key,
      gtsam::Key B1_key,
      gtsam::Key R2_key,
      gtsam::Key P2_key,
      gtsam::Key B2_key,
      gtsam::Key R3_key,
      gtsam::Key P3_key,
      gtsam::Key B3_key,
      double u,
      double knot_dt,
      const gtsam::Vector3& acc_meas,
      const gtsam::Vector3& gyro_meas,
      const gtsam::Vector3& gravity_W,
      const gtsam::SharedNoiseModel& noise_model)
      : Base(noise_model,
             gtsam::KeyVector{
                 R0_key, P0_key, B0_key,
                 R1_key, P1_key, B1_key,
                 R2_key, P2_key, B2_key,
                 R3_key, P3_key, B3_key}),
        u_(u),
        knot_dt_(knot_dt),
        acc_meas_(acc_meas),
        gyro_meas_(gyro_meas),
        gravity_W_(gravity_W),
        use_analytic_jacobian_(true) {
    if (u_ < 0.0 || u_ >= 1.0) {
      throw std::runtime_error("IMUSplineFactor: u must be in [0, 1).");
    }

    if (knot_dt_ <= 0.0) {
      throw std::runtime_error("IMUSplineFactor: knot_dt must be positive.");
    }
  }

  ~IMUSplineFactor() override = default;

  void setUseAnalyticJacobian(bool use_analytic) {
    use_analytic_jacobian_ = use_analytic;
  }

  gtsam::Vector unwhitenedError(
      const gtsam::Values& values,
      gtsam::OptionalMatrixVecType H = nullptr) const override {
    const gtsam::KeyVector& ks = this->keys();

    const gtsam::Rot3 R0 = values.at<gtsam::Rot3>(ks[0]);
    const gtsam::Point3 P0 = values.at<gtsam::Point3>(ks[1]);
    const gtsam::Vector B0 = values.at<gtsam::Vector>(ks[2]);

    const gtsam::Rot3 R1 = values.at<gtsam::Rot3>(ks[3]);
    const gtsam::Point3 P1 = values.at<gtsam::Point3>(ks[4]);
    const gtsam::Vector B1 = values.at<gtsam::Vector>(ks[5]);

    const gtsam::Rot3 R2 = values.at<gtsam::Rot3>(ks[6]);
    const gtsam::Point3 P2 = values.at<gtsam::Point3>(ks[7]);
    const gtsam::Vector B2 = values.at<gtsam::Vector>(ks[8]);

    const gtsam::Rot3 R3 = values.at<gtsam::Rot3>(ks[9]);
    const gtsam::Point3 P3 = values.at<gtsam::Point3>(ks[10]);
    const gtsam::Vector B3 = values.at<gtsam::Vector>(ks[11]);

    checkBiasSize(B0);
    checkBiasSize(B1);
    checkBiasSize(B2);
    checkBiasSize(B3);

    if (use_analytic_jacobian_ && H) {
      H->resize(12);

      sym::Rot3d sym_R0(R0.toQuaternion().coeffs());
      sym::Rot3d sym_R1(R1.toQuaternion().coeffs());
      sym::Rot3d sym_R2(R2.toQuaternion().coeffs());
      sym::Rot3d sym_R3(R3.toQuaternion().coeffs());

      Eigen::Matrix<double, 12, 3> J_R0, J_P0, J_R1, J_P1, J_R2, J_P2, J_R3, J_P3;
      Eigen::Matrix<double, 12, 6> J_B0, J_B1, J_B2, J_B3;

      Eigen::Matrix<double, 12, 1> res = sym::ImuresidualWithJacobians01234567891011<double>(
          sym_R0, P0, B0,
          sym_R1, P1, B1,
          sym_R2, P2, B2,
          sym_R3, P3, B3,
          acc_meas_, gyro_meas_, gravity_W_, u_, knot_dt_, 1e-9,
          &J_R0, &J_P0, &J_B0,
          &J_R1, &J_P1, &J_B1,
          &J_R2, &J_P2, &J_B2,
          &J_R3, &J_P3, &J_B3
      );

      (*H)[0] = J_R0;
      (*H)[1] = J_P0;
      (*H)[2] = J_B0;
      (*H)[3] = J_R1;
      (*H)[4] = J_P1;
      (*H)[5] = J_B1;
      (*H)[6] = J_R2;
      (*H)[7] = J_P2;
      (*H)[8] = J_B2;
      (*H)[9] = J_R3;
      (*H)[10] = J_P3;
      (*H)[11] = J_B3;

      return res;
    }

    const gtsam::Vector e =
        residual(R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3);

    if (H) {
      H->resize(12);

      constexpr double eps_rot = 1e-6;
      constexpr double eps_pos = 1e-6;
      constexpr double eps_bias = 1e-6;

      (*H)[0]  = numericalJacobianRot(0, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_rot);
      (*H)[1]  = numericalJacobianPos(0, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_pos);
      (*H)[2]  = numericalJacobianBias(0, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_bias);

      (*H)[3]  = numericalJacobianRot(1, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_rot);
      (*H)[4]  = numericalJacobianPos(1, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_pos);
      (*H)[5]  = numericalJacobianBias(1, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_bias);

      (*H)[6]  = numericalJacobianRot(2, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_rot);
      (*H)[7]  = numericalJacobianPos(2, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_pos);
      (*H)[8]  = numericalJacobianBias(2, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_bias);

      (*H)[9]  = numericalJacobianRot(3, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_rot);
      (*H)[10] = numericalJacobianPos(3, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_pos);
      (*H)[11] = numericalJacobianBias(3, R0, P0, B0, R1, P1, B1, R2, P2, B2, R3, P3, B3, eps_bias);
    }

    return e;
  }

 private:
  bool use_analytic_jacobian_;
  double u_;
  double knot_dt_;

  gtsam::Vector3 acc_meas_;
  gtsam::Vector3 gyro_meas_;
  gtsam::Vector3 gravity_W_;

  static void checkBiasSize(const gtsam::Vector& b) {
    if (b.size() != 6) {
      throw std::runtime_error("IMUSplineFactor: bias vector must have size 6.");
    }
  }

  static gtsam::Vector3 lambda(double u) {
    const double u2 = u * u;
    const double u3 = u2 * u;

    gtsam::Vector3 l;
    l << (5.0 + 3.0 * u - 3.0 * u2 + u3) / 6.0,
         (1.0 + 3.0 * u + 3.0 * u2 - 2.0 * u3) / 6.0,
         u3 / 6.0;
    return l;
  }

  static gtsam::Vector3 lambdaDot(double u, double dt) {
    const double u2 = u * u;

    gtsam::Vector3 ldot_du;
    ldot_du << (3.0 - 6.0 * u + 3.0 * u2) / 6.0,
               (3.0 + 6.0 * u - 6.0 * u2) / 6.0,
               (3.0 * u2) / 6.0;

    return ldot_du / dt;
  }

  static gtsam::Vector3 lambdaDDot(double u, double dt) {
    gtsam::Vector3 lddot_du;
    lddot_du << (-6.0 + 6.0 * u) / 6.0,
                (6.0 - 12.0 * u) / 6.0,
                (6.0 * u) / 6.0;

    return lddot_du / (dt * dt);
  }

  static gtsam::Rot3 retractRot(
      const gtsam::Rot3& R,
      const gtsam::Vector3& dtheta) {
    return gtsam::traits<gtsam::Rot3>::Retract(R, dtheta);
  }

  static gtsam::Point3 retractPoint(
      const gtsam::Point3& p,
      const gtsam::Vector3& dp) {
    return p + dp;
  }

  static gtsam::Vector retractBias(
      const gtsam::Vector& b,
      const gtsam::Vector& db) {
    return b + db;
  }

  gtsam::Rot3 interpolateRotationAtU(
      double u,
      const gtsam::Rot3& R0,
      const gtsam::Rot3& R1,
      const gtsam::Rot3& R2,
      const gtsam::Rot3& R3) const {
    if (u < 0.0 || u >= 1.0) {
      throw std::runtime_error("IMUSplineFactor: interpolateRotationAtU outside [0,1).");
    }

    const gtsam::Vector3 l = lambda(u);

    const gtsam::Vector3 d1 = gtsam::Rot3::Logmap(R0.inverse().compose(R1));
    const gtsam::Vector3 d2 = gtsam::Rot3::Logmap(R1.inverse().compose(R2));
    const gtsam::Vector3 d3 = gtsam::Rot3::Logmap(R2.inverse().compose(R3));

    return R0
        .compose(gtsam::Rot3::Expmap(l(0) * d1))
        .compose(gtsam::Rot3::Expmap(l(1) * d2))
        .compose(gtsam::Rot3::Expmap(l(2) * d3));
  }

  gtsam::Rot3 interpolateRotation(
      const gtsam::Rot3& R0,
      const gtsam::Rot3& R1,
      const gtsam::Rot3& R2,
      const gtsam::Rot3& R3) const {
    return interpolateRotationAtU(u_, R0, R1, R2, R3);
  }

  gtsam::Point3 interpolatePosition(
      const gtsam::Point3& P0,
      const gtsam::Point3& P1,
      const gtsam::Point3& P2,
      const gtsam::Point3& P3) const {
    const gtsam::Vector3 l = lambda(u_);

    return P0
         + l(0) * (P1 - P0)
         + l(1) * (P2 - P1)
         + l(2) * (P3 - P2);
  }

  gtsam::Vector3 interpolateAcceleration(
      const gtsam::Point3& P0,
      const gtsam::Point3& P1,
      const gtsam::Point3& P2,
      const gtsam::Point3& P3) const {
    const gtsam::Vector3 lddot = lambdaDDot(u_, knot_dt_);

    return lddot(0) * (P1 - P0)
         + lddot(1) * (P2 - P1)
         + lddot(2) * (P3 - P2);
  }

  gtsam::Vector interpolateBias(
      const gtsam::Vector& B0,
      const gtsam::Vector& B1,
      const gtsam::Vector& B2,
      const gtsam::Vector& B3) const {
    const gtsam::Vector3 l = lambda(u_);

    return B0
         + l(0) * (B1 - B0)
         + l(1) * (B2 - B1)
         + l(2) * (B3 - B2);
  }

  gtsam::Vector interpolateBiasDot(
      const gtsam::Vector& B0,
      const gtsam::Vector& B1,
      const gtsam::Vector& B2,
      const gtsam::Vector& B3) const {
    const gtsam::Vector3 ldot = lambdaDot(u_, knot_dt_);

    return ldot(0) * (B1 - B0)
         + ldot(1) * (B2 - B1)
         + ldot(2) * (B3 - B2);
  }

  /**
   * Numerical body-frame angular velocity:
   *
   *   omega_body = vee(R(t)^T * Rdot(t))
   *
   * This is the prototype implementation.
   * Later replace this with the analytic recursive quaternion/SO(3) formula.
   */
  gtsam::Vector3 interpolateBodyAngularVelocity(
      const gtsam::Rot3& R0,
      const gtsam::Rot3& R1,
      const gtsam::Rot3& R2,
      const gtsam::Rot3& R3) const {
    const double eps_t = std::min(1e-4, 0.01 * knot_dt_);
    const double eps_u = eps_t / knot_dt_;

    const gtsam::Rot3 Rt = interpolateRotationAtU(u_, R0, R1, R2, R3);

    if (u_ - eps_u >= 0.0 && u_ + eps_u < 1.0) {
      const gtsam::Rot3 Rm = interpolateRotationAtU(u_ - eps_u, R0, R1, R2, R3);
      const gtsam::Rot3 Rp = interpolateRotationAtU(u_ + eps_u, R0, R1, R2, R3);

      const gtsam::Matrix3 Rmat = Rt.matrix();
      const gtsam::Matrix3 Rdot = (Rp.matrix() - Rm.matrix()) / (2.0 * eps_t);
      const gtsam::Matrix3 Omega = Rmat.transpose() * Rdot;

      gtsam::Vector3 omega;
      omega << 0.5 * (Omega(2, 1) - Omega(1, 2)),
               0.5 * (Omega(0, 2) - Omega(2, 0)),
               0.5 * (Omega(1, 0) - Omega(0, 1));
      return omega;
    }

    if (u_ + eps_u < 1.0) {
      const gtsam::Rot3 Rp = interpolateRotationAtU(u_ + eps_u, R0, R1, R2, R3);
      return gtsam::Rot3::Logmap(Rt.inverse().compose(Rp)) / eps_t;
    }

    const gtsam::Rot3 Rm = interpolateRotationAtU(u_ - eps_u, R0, R1, R2, R3);
    return gtsam::Rot3::Logmap(Rm.inverse().compose(Rt)) / eps_t;
  }

  gtsam::Vector residual(
      const gtsam::Rot3& R0,
      const gtsam::Point3& P0,
      const gtsam::Vector& B0,
      const gtsam::Rot3& R1,
      const gtsam::Point3& P1,
      const gtsam::Vector& B1,
      const gtsam::Rot3& R2,
      const gtsam::Point3& P2,
      const gtsam::Vector& B2,
      const gtsam::Rot3& R3,
      const gtsam::Point3& P3,
      const gtsam::Vector& B3) const {
    const gtsam::Rot3 R_W_I = interpolateRotation(R0, R1, R2, R3);
    const gtsam::Vector3 pddot_W = interpolateAcceleration(P0, P1, P2, P3);
    const gtsam::Vector3 omega_body =
        interpolateBodyAngularVelocity(R0, R1, R2, R3);

    const gtsam::Vector B = interpolateBias(B0, B1, B2, B3);
    const gtsam::Vector Bdot = interpolateBiasDot(B0, B1, B2, B3);

    const gtsam::Vector3 ba = B.head<3>();
    const gtsam::Vector3 bg = B.tail<3>();

    const gtsam::Vector3 acc_pred_body =
        R_W_I.unrotate(pddot_W + gravity_W_) + ba;

    const gtsam::Vector3 gyro_pred_body =
        omega_body + bg;

    gtsam::Vector e(12);
    e.segment<3>(0) = acc_pred_body - acc_meas_;
    e.segment<3>(3) = gyro_pred_body - gyro_meas_;
    e.segment<6>(6) = Bdot;

    return e;
  }

  gtsam::Matrix numericalJacobianRot(
      int rot_index,
      const gtsam::Rot3& R0,
      const gtsam::Point3& P0,
      const gtsam::Vector& B0,
      const gtsam::Rot3& R1,
      const gtsam::Point3& P1,
      const gtsam::Vector& B1,
      const gtsam::Rot3& R2,
      const gtsam::Point3& P2,
      const gtsam::Vector& B2,
      const gtsam::Rot3& R3,
      const gtsam::Point3& P3,
      const gtsam::Vector& B3,
      double eps) const {
    gtsam::Matrix J(12, 3);

    for (int c = 0; c < 3; ++c) {
      gtsam::Vector3 d = gtsam::Vector3::Zero();
      d(c) = eps;

      gtsam::Rot3 Rp0 = R0, Rp1 = R1, Rp2 = R2, Rp3 = R3;
      gtsam::Rot3 Rm0 = R0, Rm1 = R1, Rm2 = R2, Rm3 = R3;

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

      const gtsam::Vector ep =
          residual(Rp0, P0, B0, Rp1, P1, B1, Rp2, P2, B2, Rp3, P3, B3);

      const gtsam::Vector em =
          residual(Rm0, P0, B0, Rm1, P1, B1, Rm2, P2, B2, Rm3, P3, B3);

      J.col(c) = (ep - em) / (2.0 * eps);
    }

    return J;
  }

  gtsam::Matrix numericalJacobianPos(
      int pos_index,
      const gtsam::Rot3& R0,
      const gtsam::Point3& P0,
      const gtsam::Vector& B0,
      const gtsam::Rot3& R1,
      const gtsam::Point3& P1,
      const gtsam::Vector& B1,
      const gtsam::Rot3& R2,
      const gtsam::Point3& P2,
      const gtsam::Vector& B2,
      const gtsam::Rot3& R3,
      const gtsam::Point3& P3,
      const gtsam::Vector& B3,
      double eps) const {
    gtsam::Matrix J(12, 3);

    for (int c = 0; c < 3; ++c) {
      gtsam::Vector3 d = gtsam::Vector3::Zero();
      d(c) = eps;

      gtsam::Point3 Pp0 = P0, Pp1 = P1, Pp2 = P2, Pp3 = P3;
      gtsam::Point3 Pm0 = P0, Pm1 = P1, Pm2 = P2, Pm3 = P3;

      if (pos_index == 0) {
        Pp0 = retractPoint(P0, d);
        Pm0 = retractPoint(P0, -d);
      } else if (pos_index == 1) {
        Pp1 = retractPoint(P1, d);
        Pm1 = retractPoint(P1, -d);
      } else if (pos_index == 2) {
        Pp2 = retractPoint(P2, d);
        Pm2 = retractPoint(P2, -d);
      } else if (pos_index == 3) {
        Pp3 = retractPoint(P3, d);
        Pm3 = retractPoint(P3, -d);
      }

      const gtsam::Vector ep =
          residual(R0, Pp0, B0, R1, Pp1, B1, R2, Pp2, B2, R3, Pp3, B3);

      const gtsam::Vector em =
          residual(R0, Pm0, B0, R1, Pm1, B1, R2, Pm2, B2, R3, Pm3, B3);

      J.col(c) = (ep - em) / (2.0 * eps);
    }

    return J;
  }

  gtsam::Matrix numericalJacobianBias(
      int bias_index,
      const gtsam::Rot3& R0,
      const gtsam::Point3& P0,
      const gtsam::Vector& B0,
      const gtsam::Rot3& R1,
      const gtsam::Point3& P1,
      const gtsam::Vector& B1,
      const gtsam::Rot3& R2,
      const gtsam::Point3& P2,
      const gtsam::Vector& B2,
      const gtsam::Rot3& R3,
      const gtsam::Point3& P3,
      const gtsam::Vector& B3,
      double eps) const {
    gtsam::Matrix J(12, 6);

    for (int c = 0; c < 6; ++c) {
      gtsam::Vector d = gtsam::Vector::Zero(6);
      d(c) = eps;

      gtsam::Vector Bp0 = B0, Bp1 = B1, Bp2 = B2, Bp3 = B3;
      gtsam::Vector Bm0 = B0, Bm1 = B1, Bm2 = B2, Bm3 = B3;

      if (bias_index == 0) {
        Bp0 = retractBias(B0, d);
        Bm0 = retractBias(B0, -d);
      } else if (bias_index == 1) {
        Bp1 = retractBias(B1, d);
        Bm1 = retractBias(B1, -d);
      } else if (bias_index == 2) {
        Bp2 = retractBias(B2, d);
        Bm2 = retractBias(B2, -d);
      } else if (bias_index == 3) {
        Bp3 = retractBias(B3, d);
        Bm3 = retractBias(B3, -d);
      }

      const gtsam::Vector ep =
          residual(R0, P0, Bp0, R1, P1, Bp1, R2, P2, Bp2, R3, P3, Bp3);

      const gtsam::Vector em =
          residual(R0, P0, Bm0, R1, P1, Bm1, R2, P2, Bm2, R3, P3, Bm3);

      J.col(c) = (ep - em) / (2.0 * eps);
    }

    return J;
  }
};

}  // namespace ctuwb
