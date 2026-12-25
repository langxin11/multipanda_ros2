#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "multi_mode_controller/controllers/comless_panda_compliant_osc_controller.h"
#include "multi_mode_controller/controllers/panda_compliant_osc_controller.h"
#include "multi_mode_controller/utils/controller_factory.h"

namespace panda_controllers {
namespace {

using Eigen::AngleAxisd;
using Eigen::Matrix3d;
using Eigen::Matrix4d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;

Matrix6x7d makeWellConditionedJacobian() {
  Matrix6x7d J;
  J << 0.25, -0.10,  0.15, -0.30,  0.05,  0.08, -0.02,
       0.35,  0.20, -0.22,  0.12, -0.11,  0.04,  0.03,
      -0.05,  0.42,  0.18,  0.28,  0.09, -0.14,  0.01,
       0.10, -0.30,  0.45, -0.20,  0.60,  0.15, -0.25,
      -0.15,  0.55,  0.12,  0.40, -0.20,  0.50,  0.18,
       0.80,  0.08,  0.35, -0.15,  0.25, -0.10,  0.70;
  return J;
}

Matrix7d makeSpdMassMatrix() {
  Matrix7d A;
  A << 1.8, 0.2, 0.1, 0.05, 0.02, 0.01, 0.0,
       0.2, 1.5, 0.15, 0.1, 0.03, 0.01, 0.0,
       0.1, 0.15, 1.2, 0.12, 0.04, 0.02, 0.01,
       0.05, 0.1, 0.12, 0.9, 0.05, 0.02, 0.01,
       0.02, 0.03, 0.04, 0.05, 0.5, 0.03, 0.01,
       0.01, 0.01, 0.02, 0.02, 0.03, 0.4, 0.02,
       0.0, 0.0, 0.01, 0.01, 0.01, 0.02, 0.3;
  return A;
}

TEST(CompliantOscMathTest, DefaultParametersMatchDesignSpec) {
  const auto p = PandaCompliantOscControllerParams::defaults();
  EXPECT_TRUE((p.stiffness.topLeftCorner<3, 3>().isApprox(
      2000.0 * Matrix3d::Identity())));
  EXPECT_TRUE((p.stiffness.bottomRightCorner<3, 3>().isApprox(
      150.0 * Matrix3d::Identity())));
  EXPECT_TRUE(p.damping_ratio.isApprox(Vector6d::Constant(0.85)));
  EXPECT_DOUBLE_EQ(p.nullspace_stiffness, 10.0);
  EXPECT_DOUBLE_EQ(p.operational_inertia_reg, 1e-4);
  EXPECT_TRUE(p.tcp_offset_pos.isZero());
  EXPECT_NEAR(p.tcp_offset_quat.angularDistance(Quaterniond::Identity()), 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(p.filter_alpha_pos, 0.02);
  EXPECT_DOUBLE_EQ(p.filter_alpha_rot, 0.02);
  EXPECT_TRUE(p.error_clip_pos.isApprox(Vector3d::Constant(0.010)));
  EXPECT_TRUE(p.error_clip_rot.isApprox(Vector3d::Constant(0.12)));
  EXPECT_TRUE(p.enable_integral);
  EXPECT_TRUE(p.ki_pos.isApprox(Vector3d::Constant(600.0)));
  EXPECT_TRUE(p.ki_rot.isApprox(Vector3d::Constant(35.0)));
  EXPECT_DOUBLE_EQ(p.i_clamp_force, 12.0);
  EXPECT_DOUBLE_EQ(p.i_clamp_torque, 2.5);
  EXPECT_DOUBLE_EQ(p.contact_force_threshold, 8.0);
  EXPECT_DOUBLE_EQ(p.contact_torque_threshold, 3.5);
  EXPECT_DOUBLE_EQ(p.integral_decay_rate, 2.0);
  EXPECT_DOUBLE_EQ(p.max_torque_rate_nm_per_step, 0.8);
  Vector7d expected_tau_max;
  expected_tau_max << 87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0;
  EXPECT_TRUE(p.tau_max.isApprox(expected_tau_max));
}

TEST(CompliantOscMathTest, TcpPoseJacobianAndWrenchTransformArePhysicallyExact) {
  const Matrix3d R_O_ee =
      (AngleAxisd(0.7, Vector3d::UnitZ()) *
       AngleAxisd(-0.4, Vector3d::UnitY()) *
       AngleAxisd(0.25, Vector3d::UnitX())).toRotationMatrix();
  const Vector3d p_O_ee(0.45, -0.12, 0.38);

  Matrix4d O_T_EE = Matrix4d::Identity();
  O_T_EE.block<3, 3>(0, 0) = R_O_ee;
  O_T_EE.block<3, 1>(0, 3) = p_O_ee;

  const Vector3d p_off(0.01, -0.02, 0.185);
  const Quaterniond q_off(AngleAxisd(0.5, Vector3d(1.0, 2.0, -1.0).normalized()));

  const auto tcp = compliant_osc::computeTcpPose(O_T_EE, p_off, q_off);
  const Vector3d expected_lever = R_O_ee * p_off;
  EXPECT_TRUE(tcp.lever_arm_O.isApprox(expected_lever, 1e-12));
  EXPECT_TRUE(tcp.position.isApprox(p_O_ee + expected_lever, 1e-12));
  const Matrix3d expected_R_tcp = R_O_ee * q_off.toRotationMatrix();
  EXPECT_TRUE(tcp.orientation.toRotationMatrix().isApprox(expected_R_tcp, 1e-12));

  // Identity offset returns exact EE pose and Jacobian.
  const auto flange_tcp = compliant_osc::computeTcpPose(
      O_T_EE, Vector3d::Zero(), Quaterniond::Identity());
  EXPECT_TRUE(flange_tcp.position.isApprox(p_O_ee, 1e-12));
  EXPECT_TRUE(flange_tcp.orientation.toRotationMatrix().isApprox(R_O_ee, 1e-12));

  const Matrix6x7d J_ee = makeWellConditionedJacobian();
  const Matrix6x7d J_tcp =
      compliant_osc::computeTcpZeroJacobian(J_ee, R_O_ee, p_off);
  EXPECT_TRUE(J_tcp.bottomRows<3>().isApprox(J_ee.bottomRows<3>(), 1e-12));

  // Verify rigid-body velocity identity: v_tcp = v_ee + omega x r.
  Vector7d dq;
  dq << 0.3, -0.4, 0.2, 0.5, -0.6, 0.1, 0.25;
  const Vector6d twist_ee = J_ee * dq;
  const Vector6d twist_tcp = J_tcp * dq;
  const Vector3d v_tcp_expected =
      twist_ee.head<3>() + twist_ee.tail<3>().cross(expected_lever);
  EXPECT_TRUE(twist_tcp.head<3>().isApprox(v_tcp_expected, 1e-12));
  EXPECT_TRUE(twist_tcp.tail<3>().isApprox(twist_ee.tail<3>(), 1e-12));

  // Pure force applied at TCP creates moment r x f at EE; shifting to TCP cancels it.
  const Vector3d f_contact(3.0, -4.0, 5.0);
  Vector6d wrench_ee;
  wrench_ee.head<3>() = f_contact;
  wrench_ee.tail<3>() = expected_lever.cross(f_contact);
  const Vector6d wrench_tcp_pure =
      compliant_osc::shiftWrenchToTcp(wrench_ee, R_O_ee, p_off);
  EXPECT_TRUE(wrench_tcp_pure.head<3>().isApprox(f_contact, 1e-12));
  EXPECT_NEAR(wrench_tcp_pure.tail<3>().norm(), 0.0, 1e-12);

  // Virtual work invariance for an arbitrary wrench: J_tcp^T * W_tcp == J_ee^T * W_ee.
  Vector6d arbitrary_wrench_ee;
  arbitrary_wrench_ee << 4.2, -1.7, 8.5, 0.6, -0.9, 0.3;
  const Vector6d arbitrary_wrench_tcp =
      compliant_osc::shiftWrenchToTcp(arbitrary_wrench_ee, R_O_ee, p_off);
  const Vector7d tau_from_ee = J_ee.transpose() * arbitrary_wrench_ee;
  const Vector7d tau_from_tcp = J_tcp.transpose() * arbitrary_wrench_tcp;
  EXPECT_TRUE(tau_from_tcp.isApprox(tau_from_ee, 1e-12));
}

TEST(CompliantOscMathTest, TargetSmoothingEmaAndShortestPathSlerp) {
  Vector3d pos_f(0.0, 0.0, 0.0);
  Quaterniond quat_f = Quaterniond::Identity();
  const Vector3d pos_d(1.0, -2.0, 0.5);
  // Negated quaternion represents the exact same 90-deg Z rotation.
  const Quaterniond quat_d_pos(AngleAxisd(M_PI / 2.0, Vector3d::UnitZ()));
  const Quaterniond quat_d_neg(-quat_d_pos.coeffs());

  compliant_osc::smoothTargetPose(pos_f, quat_f, pos_d, quat_d_neg, 0.25, 0.5);
  EXPECT_TRUE(pos_f.isApprox(0.25 * pos_d, 1e-12));
  const Quaterniond expected_mid(AngleAxisd(M_PI / 4.0, Vector3d::UnitZ()));
  EXPECT_NEAR(quat_f.angularDistance(expected_mid), 0.0, 1e-12);
  EXPECT_NEAR(quat_f.norm(), 1.0, 1e-12);

  // Over many steps at default alpha=0.02, filtered pose converges smoothly.
  for (int i = 0; i < 600; ++i) {
    compliant_osc::smoothTargetPose(pos_f, quat_f, pos_d, quat_d_neg, 0.02, 0.02);
  }
  EXPECT_NEAR((pos_f - pos_d).norm(), 0.0, 1e-4);
  EXPECT_NEAR(quat_f.angularDistance(quat_d_pos), 0.0, 1e-4);
  EXPECT_NEAR(quat_f.norm(), 1.0, 1e-12);
}

TEST(CompliantOscMathTest, PoseErrorAndSerlPerAxisErrorClipping) {
  const Vector3d p_curr(0.5, 0.2, 0.3);
  const Vector3d p_targ(0.1, 0.205, 0.9);
  const Quaterniond q_targ = Quaterniond::Identity();
  const Quaterniond q_curr(AngleAxisd(0.6, Vector3d::UnitZ()));

  // Equivalent negated target quaternion must yield the exact same shortest-path error.
  const Vector6d err_pos_sign = compliant_osc::computePoseError(
      p_curr, q_curr, p_targ, q_targ);
  const Vector6d err_neg_sign = compliant_osc::computePoseError(
      p_curr, q_curr, p_targ, Quaterniond(-q_targ.coeffs()));
  EXPECT_TRUE(err_pos_sign.isApprox(err_neg_sign, 1e-12));
  EXPECT_TRUE(err_pos_sign.head<3>().isApprox(Vector3d(0.4, -0.005, -0.6), 1e-12));
  EXPECT_TRUE(err_pos_sign.tail<3>().isApprox(Vector3d(0.0, 0.0, 0.6), 1e-12));

  // Tiny angle stability (no NaN / division by zero).
  const Quaterniond q_tiny(AngleAxisd(1e-14, Vector3d::UnitX()));
  const Vector6d err_tiny = compliant_osc::computePoseError(
      p_curr, q_tiny, p_curr, Quaterniond::Identity());
  ASSERT_TRUE(err_tiny.allFinite());
  EXPECT_NEAR(err_tiny[3], 1e-14, 1e-20);

  // SERL per-axis clipping bounds large error while preserving unclipped axes.
  const auto defaults = PandaCompliantOscControllerParams::defaults();
  const auto clipped = compliant_osc::clipPoseError(
      err_pos_sign, defaults.error_clip_pos, defaults.error_clip_rot);
  EXPECT_TRUE(clipped.any_clipped);
  EXPECT_DOUBLE_EQ(clipped.error_clipped[0], 0.010);
  EXPECT_NEAR(clipped.error_clipped[1], -0.005, 1e-12);
  EXPECT_DOUBLE_EQ(clipped.error_clipped[2], -0.010);
  EXPECT_DOUBLE_EQ(clipped.error_clipped[3], 0.0);
  EXPECT_DOUBLE_EQ(clipped.error_clipped[4], 0.0);
  EXPECT_DOUBLE_EQ(clipped.error_clipped[5], 0.12);

  // Default K_xyz=2000 * e_max=0.010 caps per-axis spring force at 20 N,
  // and K_rpy=150 * e_max=0.12 caps per-axis rotational torque at 18 Nm.
  const Vector6d spring_wrench = -defaults.stiffness * clipped.error_clipped;
  EXPECT_NEAR(spring_wrench.head<3>().cwiseAbs().maxCoeff(), 20.0, 1e-9);
  EXPECT_NEAR(spring_wrench.tail<3>().cwiseAbs().maxCoeff(), 18.0, 1e-9);

  // Small unclipped error sets any_clipped=false.
  Vector6d small_err;
  small_err << 0.002, -0.003, 0.001, 0.01, -0.02, 0.03;
  const auto unclipped = compliant_osc::clipPoseError(
      small_err, defaults.error_clip_pos, defaults.error_clip_rot);
  EXPECT_FALSE(unclipped.any_clipped);
  EXPECT_TRUE(unclipped.error_clipped.isApprox(small_err, 1e-12));
}

TEST(CompliantOscMathTest, ContactGatedIntegralAccumulatesFreezesAndDecays) {
  auto params = PandaCompliantOscControllerParams::defaults();
  Vector6d integral = Vector6d::Zero();
  Vector6d small_err;
  small_err << -0.005, 0.0, 0.0, -0.05, 0.0, 0.0;
  Vector6d free_space_wrench;
  free_space_wrench << 1.0, 0.5, -0.5, 0.1, 0.0, 0.0;

  // 1. Accumulates in restoring direction (-Ki * e * dt) in free space.
  const auto res1 = compliant_osc::updateContactGatedIntegral(
      integral, small_err, false, free_space_wrench, params, 0.001);
  EXPECT_TRUE(res1.integrating);
  EXPECT_FALSE(res1.in_contact);
  EXPECT_NEAR(integral[0], 600.0 * 0.005 * 0.001, 1e-12);
  EXPECT_NEAR(integral[3], 35.0 * 0.05 * 0.001, 1e-12);

  // 2. Clamps cleanly at i_clamp_force=12.0 N and i_clamp_torque=2.5 Nm.
  for (int i = 0; i < 20000; ++i) {
    compliant_osc::updateContactGatedIntegral(
        integral, small_err, false, free_space_wrench, params, 0.001);
  }
  EXPECT_NEAR(integral.head<3>().norm(), 12.0, 1e-9);
  EXPECT_NEAR(integral.tail<3>().norm(), 2.5, 1e-9);

  // 3. Contact force > 8.0 N immediately freezes integration and decays smoothly.
  Vector6d contact_force_wrench;
  contact_force_wrench << 0.0, 0.0, 9.0, 0.0, 0.0, 0.0;
  const double before_f = integral[0];
  const double before_m = integral[3];
  const auto res_contact_f = compliant_osc::updateContactGatedIntegral(
      integral, small_err, false, contact_force_wrench, params, 0.001);
  EXPECT_FALSE(res_contact_f.integrating);
  EXPECT_TRUE(res_contact_f.in_contact);
  const double expected_factor = 1.0 - params.integral_decay_rate * 0.001;
  EXPECT_NEAR(integral[0], before_f * expected_factor, 1e-12);
  EXPECT_NEAR(integral[3], before_m * expected_factor, 1e-12);

  // 4. Contact torque > 3.5 Nm also freezes and decays.
  Vector6d contact_torque_wrench;
  contact_torque_wrench << 0.5, 0.0, 0.0, 0.0, 4.0, 0.0;
  const double before_f2 = integral[0];
  const auto res_contact_m = compliant_osc::updateContactGatedIntegral(
      integral, small_err, false, contact_torque_wrench, params, 0.001);
  EXPECT_FALSE(res_contact_m.integrating);
  EXPECT_TRUE(res_contact_m.in_contact);
  EXPECT_NEAR(integral[0], before_f2 * expected_factor, 1e-12);

  // 5. Clipped error (anti-windup) freezes and decays even with zero external force.
  const double before_clip = integral[0];
  const auto res_clip = compliant_osc::updateContactGatedIntegral(
      integral, small_err, true, Vector6d::Zero(), params, 0.001);
  EXPECT_FALSE(res_clip.integrating);
  EXPECT_FALSE(res_clip.in_contact);
  EXPECT_NEAR(integral[0], before_clip * expected_factor, 1e-12);

  // 6. Disabling enable_integral freezes and decays toward zero.
  params.enable_integral = false;
  for (int i = 0; i < 3000; ++i) {
    const auto r = compliant_osc::updateContactGatedIntegral(
        integral, small_err, false, Vector6d::Zero(), params, 0.001);
    EXPECT_FALSE(r.integrating);
  }
  EXPECT_LT(integral.norm(), 0.05);

  // 7. Non-finite external wrench fails safe (in_contact=true, freezes/decays).
  params.enable_integral = true;
  integral = Vector6d::Constant(1.0);
  Vector6d nan_wrench = Vector6d::Zero();
  nan_wrench[2] = std::numeric_limits<double>::quiet_NaN();
  const auto res_nan = compliant_osc::updateContactGatedIntegral(
      integral, small_err, false, nan_wrench, params, 0.001);
  EXPECT_FALSE(res_nan.integrating);
  EXPECT_TRUE(res_nan.in_contact);
  EXPECT_LT(integral[0], 1.0);
}

TEST(CompliantOscMathTest, RealRobotFreeSpaceWrenchNoiseKeepsIntegralActiveWhileGenuineContactFreezes) {
  const auto params = PandaCompliantOscControllerParams::defaults();
  const double dt = compliant_osc::kDefaultDt;
  const double decay_factor = 1.0 - params.integral_decay_rate * dt;

  Vector6d integral = Vector6d::Zero();
  Vector6d small_err;
  small_err << -0.004, 0.002, -0.003, -0.03, 0.02, -0.01;

  // Real-Panda free-space wrench noise baseline: |f|=4.5 N, |m|=2.2 Nm.
  // Both are below default thresholds (8.0 N, 3.5 Nm), so integral stays active.
  Vector6d free_space_noise;
  free_space_noise.head<3>() = Vector3d(1.0, -2.0, 2.0).normalized() * 4.5;
  free_space_noise.tail<3>() = Vector3d(-1.0, 0.5, 1.5).normalized() * 2.2;
  ASSERT_NEAR(free_space_noise.head<3>().norm(), 4.5, 1e-12);
  ASSERT_NEAR(free_space_noise.tail<3>().norm(), 2.2, 1e-12);

  for (int i = 0; i < 200; ++i) {
    const auto res = compliant_osc::updateContactGatedIntegral(
        integral, small_err, false, free_space_noise, params, dt);
    ASSERT_TRUE(res.integrating);
    ASSERT_FALSE(res.in_contact);
  }
  const Vector3d expected_f = -params.ki_pos.cwiseProduct(small_err.head<3>()) * (200 * dt);
  const Vector3d expected_m = -params.ki_rot.cwiseProduct(small_err.tail<3>()) * (200 * dt);
  EXPECT_TRUE(integral.head<3>().isApprox(expected_f, 1e-12));
  EXPECT_TRUE(integral.tail<3>().isApprox(expected_m, 1e-12));

  // Genuine force contact: |f|=9.0 N (> 8.0 N) with free-space torque |m|=2.2 Nm.
  // Integral must freeze and decay monotonically.
  Vector6d genuine_force_contact = free_space_noise;
  genuine_force_contact.head<3>() = Vector3d(0.0, 1.0, 2.0).normalized() * 9.0;
  ASSERT_NEAR(genuine_force_contact.head<3>().norm(), 9.0, 1e-12);

  const Vector6d before_force_contact = integral;
  for (int i = 0; i < 50; ++i) {
    const double prev_norm = integral.norm();
    const auto res = compliant_osc::updateContactGatedIntegral(
        integral, small_err, false, genuine_force_contact, params, dt);
    ASSERT_FALSE(res.integrating);
    ASSERT_TRUE(res.in_contact);
    EXPECT_LT(integral.norm(), prev_norm);
  }
  EXPECT_TRUE(integral.isApprox(
      before_force_contact * std::pow(decay_factor, 50), 1e-12));

  // Returning to free-space wrench noise resumes integration cleanly.
  const double norm_before_resume = integral.norm();
  const auto res_resume = compliant_osc::updateContactGatedIntegral(
      integral, small_err, false, free_space_noise, params, dt);
  EXPECT_TRUE(res_resume.integrating);
  EXPECT_FALSE(res_resume.in_contact);
  EXPECT_GT(integral.norm(), norm_before_resume);

  // Genuine torque contact: |m|=4.0 Nm (> 3.5 Nm) with free-space force |f|=4.5 N.
  // Integral must again freeze and decay monotonically.
  Vector6d genuine_torque_contact = free_space_noise;
  genuine_torque_contact.tail<3>() = Vector3d(1.0, 1.0, -1.0).normalized() * 4.0;
  ASSERT_NEAR(genuine_torque_contact.tail<3>().norm(), 4.0, 1e-12);

  const Vector6d before_torque_contact = integral;
  for (int i = 0; i < 50; ++i) {
    const double prev_norm = integral.norm();
    const auto res = compliant_osc::updateContactGatedIntegral(
        integral, small_err, false, genuine_torque_contact, params, dt);
    ASSERT_FALSE(res.integrating);
    ASSERT_TRUE(res.in_contact);
    EXPECT_LT(integral.norm(), prev_norm);
  }
  EXPECT_TRUE(integral.isApprox(
      before_torque_contact * std::pow(decay_factor, 50), 1e-12));
}

TEST(CompliantOscMathTest, OperationalInertiaAndNullspaceProjection) {
  const Matrix6x7d J = makeWellConditionedJacobian();
  const Matrix7d M = makeSpdMassMatrix();

  const auto dyn = compliant_osc::computeOperationalSpaceDynamics(J, M, 1e-9);
  EXPECT_TRUE(dyn.lambda.isApprox(dyn.lambda.transpose(), 1e-12));

  // Verify Lambda * (J M^-1 J^T) ~ I.
  const Matrix6d JMinvJT = J * M.ldlt().solve(J.transpose());
  EXPECT_TRUE((dyn.lambda * JMinvJT).isApprox(Matrix6d::Identity(), 1e-6));

  // Verify dynamically consistent nullspace produces zero task-space acceleration:
  // J * M^-1 * (N * tau0) == 0.
  Vector7d tau0;
  tau0 << 5.0, -3.0, 2.5, -4.0, 1.2, -0.8, 0.6;
  const Vector7d tau_null = dyn.nullspace_projector * tau0;
  const Vector6d task_accel = J * M.ldlt().solve(tau_null);
  EXPECT_NEAR(task_accel.norm(), 0.0, 1e-6);

  // Verify regularization keeps Lambda and N finite at an exact kinematic singularity.
  Matrix6x7d J_singular = J;
  J_singular.row(2).setZero();
  const auto dyn_sing =
      compliant_osc::computeOperationalSpaceDynamics(J_singular, M, 1e-4);
  EXPECT_TRUE(dyn_sing.lambda.allFinite());
  EXPECT_TRUE(dyn_sing.nullspace_projector.allFinite());
  EXPECT_NEAR(dyn_sing.lambda(2, 2), 1.0 / 1e-4, 1e-6);
}

TEST(CompliantOscMathTest, TorqueAmplitudeAndRateIntersectionLimiter) {
  Vector7d tau_max;
  tau_max << 87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0;

  // Amplitude-only clip when has_prev=false.
  Vector7d huge_raw;
  huge_raw << 120.0, -100.0, 50.0, -90.0, 20.0, -15.0, 5.0;
  const Vector7d amp_only = compliant_osc::limitTorqueAndRate(
      huge_raw, Vector7d::Zero(), false, tau_max, 0.8);
  Vector7d expected_amp;
  expected_amp << 87.0, -87.0, 50.0, -87.0, 12.0, -12.0, 5.0;
  EXPECT_TRUE(amp_only.isApprox(expected_amp, 1e-12));

  // Rate-limited step from prev=0 at 0.8 Nm/step.
  const Vector7d rate_step = compliant_osc::limitTorqueAndRate(
      huge_raw, Vector7d::Zero(), true, tau_max, 0.8);
  Vector7d expected_step;
  expected_step << 0.8, -0.8, 0.8, -0.8, 0.8, -0.8, 0.8;
  EXPECT_TRUE(rate_step.isApprox(expected_step, 1e-12));

  // Intersection near amplitude boundary: prev=11.6, max=12.0, rate=0.8 -> cap at 12.0.
  Vector7d prev_near_bound;
  prev_near_bound << 86.7, -86.6, 0.0, 0.0, 11.6, -11.7, 0.0;
  Vector7d push_past;
  push_past << 100.0, -100.0, 0.3, -0.4, 20.0, -20.0, 0.0;
  const Vector7d clipped_inter = compliant_osc::limitTorqueAndRate(
      push_past, prev_near_bound, true, tau_max, 0.8);
  EXPECT_DOUBLE_EQ(clipped_inter[0], 87.0);
  EXPECT_DOUBLE_EQ(clipped_inter[1], -87.0);
  EXPECT_DOUBLE_EQ(clipped_inter[2], 0.3);
  EXPECT_DOUBLE_EQ(clipped_inter[3], -0.4);
  EXPECT_DOUBLE_EQ(clipped_inter[4], 12.0);
  EXPECT_DOUBLE_EQ(clipped_inter[5], -12.0);

  // Safe intersection fallback when lo > hi (prev outside [-tau_max, tau_max]).
  Vector7d bad_prev;
  bad_prev << 95.0, -95.0, 0.0, 0.0, 15.0, -15.0, 0.0;
  const Vector7d recovered = compliant_osc::limitTorqueAndRate(
      Vector7d::Zero(), bad_prev, true, tau_max, 0.8);
  ASSERT_TRUE(recovered.allFinite());
  EXPECT_DOUBLE_EQ(recovered[0], 87.0);
  EXPECT_DOUBLE_EQ(recovered[1], -87.0);
  EXPECT_DOUBLE_EQ(recovered[4], 12.0);
  EXPECT_DOUBLE_EQ(recovered[5], -12.0);

  // Non-finite raw torque fails safely without emitting NaN/Inf.
  Vector7d nan_raw = Vector7d::Zero();
  nan_raw[0] = std::numeric_limits<double>::quiet_NaN();
  nan_raw[4] = std::numeric_limits<double>::infinity();
  Vector7d safe_prev;
  safe_prev << 3.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0;
  const Vector7d safe_out = compliant_osc::limitTorqueAndRate(
      nan_raw, safe_prev, true, tau_max, 0.8);
  ASSERT_TRUE(safe_out.allFinite());
  EXPECT_DOUBLE_EQ(safe_out[0], 3.0);
  EXPECT_DOUBLE_EQ(safe_out[4], 2.0);
}

TEST(CompliantOscMathTest, FullStepZeroJumpStartupTcpResyncAndResetIntegral) {
  auto params = PandaCompliantOscControllerParams::defaults();
  params.tcp_offset_pos = Vector3d(0.0, 0.0, 0.18);
  params.tcp_offset_quat = Quaterniond(AngleAxisd(0.25, Vector3d::UnitZ()));

  compliant_osc::CompliantOscStepInput in;
  in.O_T_EE = Matrix4d::Identity();
  in.O_T_EE.block<3, 1>(0, 3) = Vector3d(0.4, 0.1, 0.5);
  in.J_ee = makeWellConditionedJacobian();
  in.mass = makeSpdMassMatrix();
  in.coriolis << 0.1, -0.2, 0.05, 0.02, -0.01, 0.03, -0.02;
  in.q << 0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.7;
  in.dq.setZero();
  in.desired_q_n = in.q;
  // Pass a far-away desired pose on tick 0; activation must still auto-sync with zero error.
  in.desired_pos = Vector3d(0.9, 0.9, 0.9);
  in.desired_quat = Quaterniond(AngleAxisd(1.0, Vector3d::UnitX()));

  compliant_osc::CompliantOscStepState state;
  const auto out0 = compliant_osc::computeCompliantOscStep(in, params, state);
  EXPECT_TRUE(out0.tcp_resynced);
  EXPECT_NEAR(out0.error_raw.norm(), 0.0, 1e-12);
  EXPECT_NEAR(out0.integral_wrench.norm(), 0.0, 1e-12);
  EXPECT_TRUE(out0.tau_raw.isApprox(in.coriolis, 1e-12));

  // Build up nonzero integral in free space with a small steady target offset.
  in.desired_pos = out0.tcp_pose.position + Vector3d(0.0, 0.0, 0.005);
  in.desired_quat = out0.tcp_pose.orientation;
  compliant_osc::CompliantOscStepOutput out_last = out0;
  for (int step = 0; step < 300; ++step) {
    const Vector7d prev_tau = out_last.tau;
    out_last = compliant_osc::computeCompliantOscStep(in, params, state);
    EXPECT_LE((out_last.tau - prev_tau).cwiseAbs().maxCoeff(),
              params.max_torque_rate_nm_per_step + 1e-12);
  }
  EXPECT_GT(out_last.integral_wrench[2], 0.1);

  // Switch TCP offset to bare flange [0,0,0] / identity quat at runtime:
  // filtered target must re-sync cleanly (zero pose error) and preserve torque rate bound.
  const Matrix6x7d J_old = compliant_osc::computeTcpZeroJacobian(
      in.J_ee, out0.tcp_pose.R_O_ee, params.tcp_offset_pos);
  const Vector7d integral_tau_before = J_old.transpose() * out_last.integral_wrench;

  params.tcp_offset_pos = Vector3d::Zero();
  params.tcp_offset_quat = Quaterniond::Identity();
  ++params.tcp_offset_version;

  const auto out_switch = compliant_osc::computeCompliantOscStep(in, params, state);
  EXPECT_TRUE(out_switch.tcp_resynced);
  EXPECT_NEAR(out_switch.error_raw.norm(), 0.0, 1e-12);
  EXPECT_TRUE(out_switch.tcp_pose.position.isApprox(Vector3d(0.4, 0.1, 0.5), 1e-12));
  EXPECT_LE((out_switch.tau - out_last.tau).cwiseAbs().maxCoeff(),
            params.max_torque_rate_nm_per_step + 1e-12);
  // Check integral wrench torque continuity across TCP shift (within clamp).
  const Matrix6x7d J_new = compliant_osc::computeTcpZeroJacobian(
      in.J_ee, out_switch.tcp_pose.R_O_ee, params.tcp_offset_pos);
  const Vector7d integral_tau_after = J_new.transpose() * out_switch.integral_wrench;
  EXPECT_TRUE(integral_tau_after.isApprox(integral_tau_before, 1e-9));

  // Trigger reset_integral: integral immediately clears, output stays rate-limited.
  ++params.reset_integral_seq;
  in.desired_pos = out_switch.tcp_pose.position;
  in.desired_quat = out_switch.tcp_pose.orientation;
  const auto out_reset = compliant_osc::computeCompliantOscStep(in, params, state);
  EXPECT_NEAR(out_reset.integral_wrench.norm(), 0.0, 1e-12);
  EXPECT_LE((out_reset.tau - out_switch.tau).cwiseAbs().maxCoeff(),
            params.max_torque_rate_nm_per_step + 1e-12);

  // Contact-gating end-to-end check: accumulate integral in free space, then apply
  // a 9.0 N contact force (> 8.0 N threshold) and verify integral freezes and decays monotonically.
  in.desired_pos = out_reset.tcp_pose.position + Vector3d(0.0, 0.0, 0.005);
  in.O_F_ext_ee.setZero();
  compliant_osc::CompliantOscStepOutput out_free = out_reset;
  for (int step = 0; step < 200; ++step) {
    out_free = compliant_osc::computeCompliantOscStep(in, params, state);
  }
  ASSERT_TRUE(out_free.integral_active);
  ASSERT_FALSE(out_free.in_contact);
  const double integral_before_contact = out_free.integral_wrench.head<3>().norm();
  ASSERT_GT(integral_before_contact, 0.05);

  in.O_F_ext_ee << 0.0, 0.0, 9.0, 0.0, 0.0, 0.0;
  const auto out_contact = compliant_osc::computeCompliantOscStep(in, params, state);
  EXPECT_TRUE(out_contact.in_contact);
  EXPECT_FALSE(out_contact.integral_active);
  EXPECT_LT(out_contact.integral_wrench.head<3>().norm(), integral_before_contact);
}

TEST(CompliantOscRosValidationTest, DesiredPoseAcceptsLargeFiniteTargetsAndRejectsInvalid) {
  PandaCompliantOscController::GoalMsg msg;
  msg.pose.position.x = 1.25;  // > 0.1 m away from origin — must be ACCEPTED!
  msg.pose.position.y = -0.85;
  msg.pose.position.z = 0.72;
  // Unnormalized valid quaternion (~120 deg rotation) — must be ACCEPTED and normalized.
  msg.pose.orientation.w = 1.0;
  msg.pose.orientation.x = 0.0;
  msg.pose.orientation.y = 0.0;
  msg.pose.orientation.z = std::sqrt(3.0);
  msg.q_n = {0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.7};

  PandaCompliantOscControllerPose parsed;
  std::string reason;
  ASSERT_TRUE(PandaCompliantOscController::parseDesiredPose(parsed, msg, &reason))
      << reason;
  EXPECT_TRUE(parsed.position.isApprox(Vector3d(1.25, -0.85, 0.72), 1e-12));
  EXPECT_NEAR(parsed.orientation.norm(), 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(parsed.q_n[3], -2.0);

  // Near-zero quaternion must be rejected.
  auto bad_quat = msg;
  bad_quat.pose.orientation.w = 0.0;
  bad_quat.pose.orientation.x = 0.0;
  bad_quat.pose.orientation.y = 0.0;
  bad_quat.pose.orientation.z = 1e-8;
  EXPECT_FALSE(PandaCompliantOscController::parseDesiredPose(parsed, bad_quat, &reason));

  // NaN position must be rejected.
  auto bad_pos = msg;
  bad_pos.pose.position.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(PandaCompliantOscController::parseDesiredPose(parsed, bad_pos, &reason));

  // Inf q_n must be rejected.
  auto bad_qn = msg;
  bad_qn.q_n[5] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(PandaCompliantOscController::parseDesiredPose(parsed, bad_qn, &reason));
}

TEST(CompliantOscRosValidationTest, ImpedanceServiceUpdatesGainsAndPreservesOscParams) {
  auto current = PandaCompliantOscControllerParams::defaults();
  current.tcp_offset_pos = Vector3d(0.0, 0.0, 0.21);
  current.filter_alpha_pos = 0.05;
  current.enable_integral = false;
  current.i_clamp_force = 5.0;
  current.tcp_offset_version = 3;

  PandaCompliantOscController::ServiceParameter::Request req;
  Matrix6d K = Matrix6d::Zero();
  K.diagonal() << 1000.0, 1000.0, 300.0, 50.0, 50.0, 30.0;
  for (int i = 0; i < 36; ++i) {
    req.stiffness[static_cast<std::size_t>(i)] = K.data()[i];
  }
  req.damping_ratio = {0.9, 0.9, 0.9, 0.9, 0.9, 0.9};
  req.nullspace_stiffness = 15.0;

  PandaCompliantOscControllerParams updated;
  std::string reason;
  ASSERT_TRUE(PandaCompliantOscController::applyImpedanceServiceRequest(
      updated, current, req, &reason))
      << reason;
  EXPECT_TRUE(updated.stiffness.isApprox(K, 1e-12));
  EXPECT_TRUE(updated.damping_ratio.isApprox(Vector6d::Constant(0.9), 1e-12));
  EXPECT_DOUBLE_EQ(updated.nullspace_stiffness, 15.0);
  // All non-service compliant-OSC params must be preserved intact.
  EXPECT_TRUE(updated.tcp_offset_pos.isApprox(current.tcp_offset_pos, 1e-12));
  EXPECT_DOUBLE_EQ(updated.filter_alpha_pos, 0.05);
  EXPECT_FALSE(updated.enable_integral);
  EXPECT_DOUBLE_EQ(updated.i_clamp_force, 5.0);
  EXPECT_EQ(updated.tcp_offset_version, 3u);

  // Asymmetric stiffness must be rejected.
  auto asym_req = req;
  asym_req.stiffness[1] = 25.0;
  EXPECT_FALSE(PandaCompliantOscController::applyImpedanceServiceRequest(
      updated, current, asym_req, &reason));

  // Out-of-range damping_ratio (< 0.2) must be rejected.
  auto bad_damp = req;
  bad_damp.damping_ratio[2] = 0.05;
  EXPECT_FALSE(PandaCompliantOscController::applyImpedanceServiceRequest(
      updated, current, bad_damp, &reason));
}

TEST(CompliantOscFactoryTest, RegistersBothControllersAndAlignsVirtualBaseSubobjects) {
  using OscRosInterface = ControllerRosInterface<
      multi_mode_control_msgs::srv::SetCartesianImpedance,
      multi_mode_control_msgs::msg::CartesianImpedanceGoal,
      PandaCompliantOscControllerParams,
      PandaCompliantOscControllerPose>;
  using OscBase = PandaControllerBase<
      PandaCompliantOscControllerParams,
      PandaCompliantOscControllerPose>;

  for (int attempt = 0; attempt < 4; ++attempt) {
    auto comless = ControllerFactory::create("comless_panda_compliant_osc_controller");
    ASSERT_NE(comless, nullptr);
    EXPECT_NE(
        dynamic_cast<ComlessPandaCompliantOscController*>(comless.get()),
        nullptr);

    auto full = ControllerFactory::create("panda_compliant_osc_controller");
    ASSERT_NE(full, nullptr);
    auto* concrete = dynamic_cast<PandaCompliantOscController*>(full.get());
    ASSERT_NE(concrete, nullptr);

    const auto is_aligned = [](const void* ptr, std::size_t alignment) {
      return (reinterpret_cast<std::uintptr_t>(ptr) % alignment) == 0;
    };

    EXPECT_TRUE(is_aligned(concrete, alignof(PandaCompliantOscController)));
    EXPECT_TRUE(is_aligned(
        static_cast<ComlessPandaCompliantOscController*>(concrete),
        alignof(ComlessPandaCompliantOscController)));
    EXPECT_TRUE(is_aligned(
        static_cast<OscRosInterface*>(concrete),
        alignof(OscRosInterface)));
    EXPECT_TRUE(is_aligned(
        static_cast<OscBase*>(concrete),
        alignof(OscBase)));
  }
}

TEST(CompliantOscRosParamsTest, DeclaresUpdatesAndValidatesRuntimeParameters) {
  const bool started_rclcpp = !rclcpp::ok();
  if (started_rclcpp) {
    rclcpp::init(0, nullptr);
  }

  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("panda_compliant_osc_controller.filter_alpha_pos", 0.04),
    });
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
        "test_compliant_osc_node", opts);
    // Simulate MultiModeController::on_init declaring YAML overrides.
    for (const auto& [pname, pval] :
         node->get_node_parameters_interface()->get_parameter_overrides()) {
      if (!node->has_parameter(pname)) {
        node->declare_parameter(pname, pval);
      }
    }

    auto raw = ControllerFactory::create("panda_compliant_osc_controller");
    ASSERT_NE(raw, nullptr);
    auto* ctrl = dynamic_cast<PandaCompliantOscController*>(raw.get());
    ASSERT_NE(ctrl, nullptr);

    ASSERT_TRUE(ctrl->init({}, node, "panda_compliant_osc_controller", "panda"));
    EXPECT_EQ(ctrl->paramPrefix(), "panda.panda_compliant_osc_controller.");

    // Fallback YAML override must seed the initial parameter cleanly, while
    // declared ROS parameter defaults match PandaCompliantOscControllerParams::defaults().
    auto p0 = ctrl->getParametersBuffered();
    EXPECT_DOUBLE_EQ(p0.filter_alpha_pos, 0.04);
    EXPECT_EQ(p0.tcp_offset_version, 0u);
    EXPECT_EQ(p0.reset_integral_seq, 0u);

    const std::string pfx = ctrl->paramPrefix();
    EXPECT_EQ(node->get_parameter(pfx + "k_xyz").as_double_array(),
              (std::vector<double>{2000.0, 2000.0, 2000.0}));
    EXPECT_EQ(node->get_parameter(pfx + "k_rpy").as_double_array(),
              (std::vector<double>{150.0, 150.0, 150.0}));
    EXPECT_EQ(node->get_parameter(pfx + "error_clip_pos").as_double_array(),
              (std::vector<double>{0.010, 0.010, 0.010}));
    EXPECT_EQ(node->get_parameter(pfx + "error_clip_rot").as_double_array(),
              (std::vector<double>{0.12, 0.12, 0.12}));
    EXPECT_EQ(node->get_parameter(pfx + "ki_pos").as_double_array(),
              (std::vector<double>{600.0, 600.0, 600.0}));
    EXPECT_EQ(node->get_parameter(pfx + "ki_rot").as_double_array(),
              (std::vector<double>{35.0, 35.0, 35.0}));
    EXPECT_DOUBLE_EQ(node->get_parameter(pfx + "i_clamp_force").as_double(), 12.0);
    EXPECT_DOUBLE_EQ(node->get_parameter(pfx + "i_clamp_torque").as_double(), 2.5);
    EXPECT_DOUBLE_EQ(node->get_parameter(pfx + "contact_force_threshold").as_double(), 8.0);
    EXPECT_DOUBLE_EQ(node->get_parameter(pfx + "contact_torque_threshold").as_double(), 3.5);
    EXPECT_EQ(node->get_parameter(pfx + "damping_ratio").as_double_array(),
              (std::vector<double>{0.85, 0.85, 0.85, 0.85, 0.85, 0.85}));

    // Update TCP offset, filter, clipping, integral, stiffness, scalar damping, and reset_integral.
    auto res_ok = node->set_parameters({
        rclcpp::Parameter(pfx + "tcp_offset_xyz", std::vector<double>{0.0, 0.0, 0.19}),
        rclcpp::Parameter(pfx + "tcp_offset_quat_wxyz", std::vector<double>{1.0, 0.0, 0.0, 0.0}),
        rclcpp::Parameter(pfx + "filter_alpha_rot", 0.05),
        rclcpp::Parameter(pfx + "error_clip_pos", std::vector<double>{0.008, 0.008, 0.008}),
        rclcpp::Parameter(pfx + "enable_integral", false),
        rclcpp::Parameter(pfx + "ki_pos", std::vector<double>{150.0, 150.0, 50.0}),
        rclcpp::Parameter(pfx + "i_clamp_force", 6.5),
        rclcpp::Parameter(pfx + "contact_force_threshold", 3.5),
        rclcpp::Parameter(pfx + "integral_decay_rate", 4.0),
        rclcpp::Parameter(pfx + "k_xyz", std::vector<double>{1200.0, 1200.0, 300.0}),
        rclcpp::Parameter(pfx + "k_rpy", std::vector<double>{50.0, 50.0, 30.0}),
        rclcpp::Parameter(pfx + "damping_ratio", 0.9),
        rclcpp::Parameter(pfx + "nullspace_stiffness", 12.0),
        rclcpp::Parameter(pfx + "max_torque_rate_nm_per_step", 0.75),
        rclcpp::Parameter(pfx + "reset_integral", true),
    });
    for (const auto& r : res_ok) {
      EXPECT_TRUE(r.successful) << r.reason;
    }

    auto p1 = ctrl->getParametersBuffered();
    EXPECT_TRUE(p1.tcp_offset_pos.isApprox(Vector3d(0.0, 0.0, 0.19), 1e-12));
    EXPECT_EQ(p1.tcp_offset_version, 1u);
    EXPECT_EQ(p1.reset_integral_seq, 1u);
    EXPECT_DOUBLE_EQ(p1.filter_alpha_rot, 0.05);
    EXPECT_TRUE(p1.error_clip_pos.isApprox(Vector3d::Constant(0.008), 1e-12));
    EXPECT_FALSE(p1.enable_integral);
    EXPECT_TRUE(p1.ki_pos.isApprox(Vector3d(150.0, 150.0, 50.0), 1e-12));
    EXPECT_DOUBLE_EQ(p1.i_clamp_force, 6.5);
    EXPECT_DOUBLE_EQ(p1.contact_force_threshold, 3.5);
    EXPECT_DOUBLE_EQ(p1.integral_decay_rate, 4.0);
    EXPECT_DOUBLE_EQ(p1.stiffness(2, 2), 300.0);
    EXPECT_DOUBLE_EQ(p1.stiffness(5, 5), 30.0);
    EXPECT_TRUE(p1.damping_ratio.isApprox(Vector6d::Constant(0.9), 1e-12));
    EXPECT_DOUBLE_EQ(p1.nullspace_stiffness, 12.0);
    EXPECT_DOUBLE_EQ(p1.max_torque_rate_nm_per_step, 0.75);

    // Calling reset_integral=true a second time must still bump reset_integral_seq.
    auto res_reset2 = node->set_parameters({
        rclcpp::Parameter(pfx + "reset_integral", true),
    });
    ASSERT_EQ(res_reset2.size(), 1u);
    EXPECT_TRUE(res_reset2[0].successful);
    EXPECT_EQ(ctrl->getParametersBuffered().reset_integral_seq, 2u);

    // Instant switch back to bare flange [0,0,0] must bump tcp_offset_version.
    auto res_flange = node->set_parameters({
        rclcpp::Parameter(pfx + "tcp_offset_xyz", std::vector<double>{0.0, 0.0, 0.0}),
    });
    ASSERT_EQ(res_flange.size(), 1u);
    EXPECT_TRUE(res_flange[0].successful);
    EXPECT_TRUE(ctrl->getParametersBuffered().tcp_offset_pos.isZero());
    EXPECT_EQ(ctrl->getParametersBuffered().tcp_offset_version, 2u);

    // 6-element damping_ratio vector update must also be accepted.
    auto res_damp_vec = node->set_parameters({
        rclcpp::Parameter(
            pfx + "damping_ratio",
            std::vector<double>{0.85, 0.85, 0.95, 0.85, 0.85, 0.90}),
    });
    ASSERT_EQ(res_damp_vec.size(), 1u);
    EXPECT_TRUE(res_damp_vec[0].successful);
    EXPECT_DOUBLE_EQ(ctrl->getParametersBuffered().damping_ratio[2], 0.95);
    EXPECT_DOUBLE_EQ(ctrl->getParametersBuffered().damping_ratio[5], 0.90);

    // Verify start()/stop() lifecycle spins up and tears down ROS topic/service cleanly.
    ctrl->start();
    ctrl->stop();

    // Invalid updates must be rejected atomically without mutating buffered state.
    const auto before_invalid = ctrl->getParametersBuffered();
    const auto res_bad_rate = node->set_parameters_atomically({
        rclcpp::Parameter(pfx + "i_clamp_force", 4.0),
        rclcpp::Parameter(pfx + "max_torque_rate_nm_per_step", 1.5),
    });
    EXPECT_FALSE(res_bad_rate.successful);
    EXPECT_DOUBLE_EQ(ctrl->getParametersBuffered().i_clamp_force, before_invalid.i_clamp_force);
    EXPECT_DOUBLE_EQ(
        ctrl->getParametersBuffered().max_torque_rate_nm_per_step,
        before_invalid.max_torque_rate_nm_per_step);

    const auto res_bad_quat = node->set_parameters_atomically({
        rclcpp::Parameter(pfx + "tcp_offset_quat_wxyz", std::vector<double>{0.0, 0.0, 0.0, 0.0}),
    });
    EXPECT_FALSE(res_bad_quat.successful);

    const auto res_bad_clip = node->set_parameters_atomically({
        rclcpp::Parameter(pfx + "error_clip_pos", std::vector<double>{0.2, 0.01, 0.01}),
    });
    EXPECT_FALSE(res_bad_clip.successful);

    const auto res_bad_thresh = node->set_parameters_atomically({
        rclcpp::Parameter(pfx + "contact_force_threshold", -1.0),
    });
    EXPECT_FALSE(res_bad_thresh.successful);

    // Destroy controller before node to verify clean callback handle deregistration.
    raw.reset();
    // Subsequent parameter changes on unrelated params must still work cleanly.
    auto res_after = node->set_parameters({
        rclcpp::Parameter(pfx + "enable_integral", true),
    });
    ASSERT_EQ(res_after.size(), 1u);
    EXPECT_TRUE(res_after[0].successful);
  }

  if (started_rclcpp && rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

}  // namespace
}  // namespace panda_controllers
