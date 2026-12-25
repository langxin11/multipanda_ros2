#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>

#include <multi_mode_controller/base/panda_controller_base.h>
#include <multi_mode_controller/utils/damping_design.h>
#include <multi_mode_controller/utils/panda_limits.h>

namespace panda_controllers {

struct PandaCompliantOscControllerPose {
  Eigen::Matrix<double, 7, 1> q_n = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

struct PandaCompliantOscControllerParams {
  Eigen::Matrix<double, 6, 6> stiffness;
  Eigen::Matrix<double, 6, 1> damping_ratio;
  double nullspace_stiffness;
  double operational_inertia_reg;

  Eigen::Vector3d tcp_offset_pos;
  Eigen::Quaterniond tcp_offset_quat;

  double filter_alpha_pos;
  double filter_alpha_rot;

  Eigen::Vector3d error_clip_pos;
  Eigen::Vector3d error_clip_rot;

  bool enable_integral;
  Eigen::Vector3d ki_pos;
  Eigen::Vector3d ki_rot;
  double i_clamp_force;
  double i_clamp_torque;
  double contact_force_threshold;
  double contact_torque_threshold;
  double integral_decay_rate;

  double max_torque_rate_nm_per_step;
  Eigen::Matrix<double, 7, 1> tau_max;

  uint64_t tcp_offset_version;
  uint64_t reset_integral_seq;

  PandaCompliantOscControllerParams() {
    *this = defaults();
  }

  static PandaCompliantOscControllerParams defaults() {
    PandaCompliantOscControllerParams p = uninitialized();
    p.stiffness.setZero();
    p.stiffness.topLeftCorner<3, 3>() = 2000.0 * Eigen::Matrix3d::Identity();
    p.stiffness.bottomRightCorner<3, 3>() = 150.0 * Eigen::Matrix3d::Identity();
    p.damping_ratio = Eigen::Matrix<double, 6, 1>::Constant(0.85);
    p.nullspace_stiffness = 10.0;
    p.operational_inertia_reg = 1e-4;

    p.tcp_offset_pos.setZero();
    p.tcp_offset_quat = Eigen::Quaterniond::Identity();

    p.filter_alpha_pos = 0.02;
    p.filter_alpha_rot = 0.02;

    p.error_clip_pos = Eigen::Vector3d::Constant(0.010);
    p.error_clip_rot = Eigen::Vector3d::Constant(0.12);

    p.enable_integral = true;
    p.ki_pos = Eigen::Vector3d::Constant(600.0);
    p.ki_rot = Eigen::Vector3d::Constant(35.0);
    p.i_clamp_force = 12.0;
    p.i_clamp_torque = 2.5;
    p.contact_force_threshold = 8.0;
    p.contact_torque_threshold = 3.5;
    p.integral_decay_rate = 2.0;

    p.max_torque_rate_nm_per_step = 0.8;
    p.tau_max = panda_limits::tau_max;

    p.tcp_offset_version = 0;
    p.reset_integral_seq = 0;
    return p;
  }

 private:
  struct UninitializedTag {};
  explicit PandaCompliantOscControllerParams(UninitializedTag) {}
  static PandaCompliantOscControllerParams uninitialized() {
    return PandaCompliantOscControllerParams(UninitializedTag{});
  }
};

namespace compliant_osc {

constexpr double kDefaultDt = 0.001;

// Hard safety limits matching the approved controller design.
constexpr double kMaxTransStiffness = 3000.0;
constexpr double kMaxRotStiffness = 300.0;
constexpr double kMinDampingRatio = 0.2;
constexpr double kMaxDampingRatio = 2.0;
constexpr double kMaxNullspaceStiffness = 100.0;
constexpr double kMinOperationalInertiaReg = 1e-8;
constexpr double kMaxOperationalInertiaReg = 1.0;
constexpr double kMaxTcpOffsetAxis = 1.0;
constexpr double kMinQuatNorm = 1e-6;
constexpr double kMinFilterAlpha = 0.001;
constexpr double kMaxFilterAlpha = 1.0;
constexpr double kMaxErrorClipPos = 0.05;
constexpr double kMaxErrorClipRot = 0.35;
constexpr double kMaxKiPos = 800.0;
constexpr double kMaxKiRot = 40.0;
constexpr double kMaxIClampForce = 15.0;
constexpr double kMaxIClampTorque = 3.0;
constexpr double kMaxContactForceThreshold = 100.0;
constexpr double kMaxContactTorqueThreshold = 50.0;
constexpr double kMaxIntegralDecayRate = 100.0;
constexpr double kMaxTorqueRateNmPerStep = 0.95;

struct TcpPose {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  Eigen::Matrix3d R_O_ee = Eigen::Matrix3d::Identity();
  Eigen::Vector3d lever_arm_O = Eigen::Vector3d::Zero();
};

struct ClippedErrorResult {
  Eigen::Matrix<double, 6, 1> error_clipped =
      Eigen::Matrix<double, 6, 1>::Zero();
  bool any_clipped = false;
};

struct IntegralUpdateResult {
  bool integrating = false;
  bool in_contact = false;
};

struct OperationalSpaceDynamics {
  Eigen::Matrix<double, 6, 6> lambda = Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::Matrix<double, 7, 7> nullspace_projector =
      Eigen::Matrix<double, 7, 7>::Identity();
};

struct CompliantOscStepInput {
  Eigen::Matrix4d O_T_EE = Eigen::Matrix4d::Identity();
  Eigen::Matrix<double, 6, 7> J_ee = Eigen::Matrix<double, 6, 7>::Zero();
  Eigen::Matrix<double, 7, 7> mass = Eigen::Matrix<double, 7, 7>::Identity();
  Eigen::Matrix<double, 7, 1> coriolis = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Matrix<double, 7, 1> q = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Matrix<double, 7, 1> dq = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Matrix<double, 6, 1> O_F_ext_ee = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Vector3d desired_pos = Eigen::Vector3d::Zero();
  Eigen::Quaterniond desired_quat = Eigen::Quaterniond::Identity();
  Eigen::Matrix<double, 7, 1> desired_q_n = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Vector3d pose_offset_pos = Eigen::Vector3d::Zero();
};

struct CompliantOscStepState {
  bool initialized = false;
  Eigen::Vector3d filtered_pos = Eigen::Vector3d::Zero();
  Eigen::Quaterniond filtered_quat = Eigen::Quaterniond::Identity();
  Eigen::Matrix<double, 6, 1> integral_wrench =
      Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 7, 1> prev_tau = Eigen::Matrix<double, 7, 1>::Zero();
  bool has_prev_tau = false;
  Eigen::Vector3d last_tcp_offset_pos = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_tcp_offset_quat = Eigen::Quaterniond::Identity();
  uint64_t last_tcp_offset_version = 0;
  uint64_t last_reset_integral_seq = 0;

  void reset() {
    initialized = false;
    filtered_pos.setZero();
    filtered_quat = Eigen::Quaterniond::Identity();
    integral_wrench.setZero();
    prev_tau.setZero();
    has_prev_tau = false;
    last_tcp_offset_pos.setZero();
    last_tcp_offset_quat = Eigen::Quaterniond::Identity();
    last_tcp_offset_version = 0;
    last_reset_integral_seq = 0;
  }
};

struct CompliantOscStepOutput {
  Eigen::Matrix<double, 7, 1> tau = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Matrix<double, 7, 1> tau_raw = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Matrix<double, 6, 1> error_raw = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> error_clipped =
      Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> external_wrench_tcp =
      Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> integral_wrench =
      Eigen::Matrix<double, 6, 1>::Zero();
  TcpPose tcp_pose;
  bool tcp_resynced = false;
  bool error_was_clipped = false;
  bool integral_active = false;
  bool in_contact = false;
};

inline Eigen::Matrix3d skewSymmetric(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
      -v.y(), v.x(), 0.0;
  return S;
}

inline Eigen::Quaterniond safeNormalizedQuaternion(
    const Eigen::Quaterniond& q) {
  if (!q.coeffs().allFinite() || q.norm() <= kMinQuatNorm) {
    return Eigen::Quaterniond::Identity();
  }
  return q.normalized();
}

inline TcpPose computeTcpPose(
    const Eigen::Matrix4d& O_T_EE,
    const Eigen::Vector3d& tcp_offset_pos,
    const Eigen::Quaterniond& tcp_offset_quat) {
  TcpPose result;
  result.R_O_ee = O_T_EE.block<3, 3>(0, 0);
  const Eigen::Vector3d p_O_ee = O_T_EE.block<3, 1>(0, 3);
  const Eigen::Quaterniond q_off = safeNormalizedQuaternion(tcp_offset_quat);
  result.lever_arm_O = result.R_O_ee * tcp_offset_pos;
  result.position = p_O_ee + result.lever_arm_O;
  result.orientation = Eigen::Quaterniond(
      result.R_O_ee * q_off.toRotationMatrix()).normalized();
  return result;
}

inline Eigen::Matrix<double, 6, 7> computeTcpZeroJacobian(
    const Eigen::Matrix<double, 6, 7>& J_ee,
    const Eigen::Matrix3d& R_O_ee,
    const Eigen::Vector3d& tcp_offset_pos) {
  Eigen::Matrix<double, 6, 7> J_tcp;
  const Eigen::Vector3d lever_arm_O = R_O_ee * tcp_offset_pos;
  J_tcp.topRows<3>() =
      J_ee.topRows<3>() - skewSymmetric(lever_arm_O) * J_ee.bottomRows<3>();
  J_tcp.bottomRows<3>() = J_ee.bottomRows<3>();
  return J_tcp;
}

inline Eigen::Matrix<double, 6, 1> shiftWrenchToTcp(
    const Eigen::Matrix<double, 6, 1>& O_F_ext_ee,
    const Eigen::Matrix3d& R_O_ee,
    const Eigen::Vector3d& tcp_offset_pos) {
  Eigen::Matrix<double, 6, 1> wrench_tcp;
  const Eigen::Vector3d lever_arm_O = R_O_ee * tcp_offset_pos;
  const Eigen::Vector3d f_O = O_F_ext_ee.head<3>();
  const Eigen::Vector3d m_ee_O = O_F_ext_ee.tail<3>();
  wrench_tcp.head<3>() = f_O;
  wrench_tcp.tail<3>() = m_ee_O - lever_arm_O.cross(f_O);
  return wrench_tcp;
}

inline void smoothTargetPose(
    Eigen::Vector3d& filtered_pos,
    Eigen::Quaterniond& filtered_quat,
    const Eigen::Vector3d& desired_pos,
    const Eigen::Quaterniond& desired_quat,
    double alpha_pos,
    double alpha_rot) {
  const double ap = std::clamp(alpha_pos, 0.0, 1.0);
  const double ar = std::clamp(alpha_rot, 0.0, 1.0);
  filtered_pos = (1.0 - ap) * filtered_pos + ap * desired_pos;

  const Eigen::Quaterniond q_f = safeNormalizedQuaternion(filtered_quat);
  Eigen::Quaterniond q_d = safeNormalizedQuaternion(desired_quat);
  if (q_f.coeffs().dot(q_d.coeffs()) < 0.0) {
    q_d.coeffs() = -q_d.coeffs();
  }
  filtered_quat = q_f.slerp(ar, q_d).normalized();
}

inline Eigen::Matrix<double, 6, 1> computePoseError(
    const Eigen::Vector3d& current_pos,
    const Eigen::Quaterniond& current_quat,
    const Eigen::Vector3d& target_pos,
    const Eigen::Quaterniond& target_quat) {
  Eigen::Matrix<double, 6, 1> error;
  error.head<3>() = current_pos - target_pos;

  const Eigen::Quaterniond q_curr = safeNormalizedQuaternion(current_quat);
  const Eigen::Quaterniond q_targ = safeNormalizedQuaternion(target_quat);
  Eigen::Quaterniond q_err = q_curr * q_targ.conjugate();
  q_err.normalize();
  if (q_err.w() < 0.0) {
    q_err.coeffs() = -q_err.coeffs();
  }

  const double sin_half = q_err.vec().norm();
  if (sin_half > 1e-12) {
    const double angle = 2.0 * std::atan2(sin_half, q_err.w());
    error.tail<3>() = (angle / sin_half) * q_err.vec();
  } else {
    error.tail<3>() = 2.0 * q_err.vec();
  }
  return error;
}

inline ClippedErrorResult clipPoseError(
    const Eigen::Matrix<double, 6, 1>& error,
    const Eigen::Vector3d& clip_pos,
    const Eigen::Vector3d& clip_rot) {
  ClippedErrorResult res;
  for (int i = 0; i < 3; ++i) {
    const double lim = std::max(0.0, clip_pos[i]);
    if (std::abs(error[i]) > lim) {
      res.any_clipped = true;
    }
    res.error_clipped[i] = std::clamp(error[i], -lim, lim);
  }
  for (int i = 0; i < 3; ++i) {
    const double lim = std::max(0.0, clip_rot[i]);
    if (std::abs(error[3 + i]) > lim) {
      res.any_clipped = true;
    }
    res.error_clipped[3 + i] = std::clamp(error[3 + i], -lim, lim);
  }
  return res;
}

inline void clampIntegralWrench(
    Eigen::Matrix<double, 6, 1>& integral_wrench,
    double i_clamp_force,
    double i_clamp_torque) {
  const double f_lim = std::max(0.0, i_clamp_force);
  const double f_norm = integral_wrench.head<3>().norm();
  if (!std::isfinite(f_norm) || f_lim <= 0.0) {
    integral_wrench.head<3>().setZero();
  } else if (f_norm > f_lim) {
    integral_wrench.head<3>() *= (f_lim / f_norm);
  }

  const double m_lim = std::max(0.0, i_clamp_torque);
  const double m_norm = integral_wrench.tail<3>().norm();
  if (!std::isfinite(m_norm) || m_lim <= 0.0) {
    integral_wrench.tail<3>().setZero();
  } else if (m_norm > m_lim) {
    integral_wrench.tail<3>() *= (m_lim / m_norm);
  }
}

inline IntegralUpdateResult updateContactGatedIntegral(
    Eigen::Matrix<double, 6, 1>& integral_wrench,
    const Eigen::Matrix<double, 6, 1>& error_clipped,
    bool error_was_clipped,
    const Eigen::Matrix<double, 6, 1>& external_wrench_tcp,
    const PandaCompliantOscControllerParams& params,
    double dt) {
  IntegralUpdateResult res;
  const double safe_dt = std::max(0.0, dt);

  const bool wrench_finite = external_wrench_tcp.allFinite();
  const double f_norm =
      wrench_finite ? external_wrench_tcp.head<3>().norm() : 0.0;
  const double m_norm =
      wrench_finite ? external_wrench_tcp.tail<3>().norm() : 0.0;

  res.in_contact = !wrench_finite ||
                   (f_norm > params.contact_force_threshold) ||
                   (m_norm > params.contact_torque_threshold);

  if (params.enable_integral && !res.in_contact && !error_was_clipped &&
      error_clipped.allFinite()) {
    res.integrating = true;
    integral_wrench.head<3>() -=
        params.ki_pos.cwiseProduct(error_clipped.head<3>()) * safe_dt;
    integral_wrench.tail<3>() -=
        params.ki_rot.cwiseProduct(error_clipped.tail<3>()) * safe_dt;
  } else {
    res.integrating = false;
    const double decay_factor =
        std::max(0.0, 1.0 - std::max(0.0, params.integral_decay_rate) * safe_dt);
    integral_wrench *= decay_factor;
  }

  clampIntegralWrench(
      integral_wrench, params.i_clamp_force, params.i_clamp_torque);
  return res;
}

inline OperationalSpaceDynamics computeOperationalSpaceDynamics(
    const Eigen::Matrix<double, 6, 7>& J_tcp,
    const Eigen::Matrix<double, 7, 7>& mass_matrix,
    double lambda_reg) {
  using Matrix6d = Eigen::Matrix<double, 6, 6>;
  using Matrix7d = Eigen::Matrix<double, 7, 7>;

  OperationalSpaceDynamics dyn;
  const Matrix7d M_sym = 0.5 * (mass_matrix + mass_matrix.transpose());
  const Eigen::Matrix<double, 7, 6> M_inv_JT =
      M_sym.ldlt().solve(J_tcp.transpose());
  Matrix6d M_x_inv = J_tcp * M_inv_JT;
  M_x_inv = 0.5 * (M_x_inv + M_x_inv.transpose());
  const Matrix6d M_x_inv_reg =
      M_x_inv + std::max(0.0, lambda_reg) * Matrix6d::Identity();

  dyn.lambda = M_x_inv_reg.ldlt().solve(Matrix6d::Identity());
  dyn.lambda = 0.5 * (dyn.lambda + dyn.lambda.transpose());

  // Dynamically consistent nullspace projector: N = I - J^T * Lambda * J * M^-1
  dyn.nullspace_projector =
      Matrix7d::Identity() -
      J_tcp.transpose() * (dyn.lambda * M_inv_JT.transpose());
  return dyn;
}

inline Eigen::Matrix<double, 7, 1> limitTorqueAndRate(
    const Eigen::Matrix<double, 7, 1>& tau_raw,
    const Eigen::Matrix<double, 7, 1>& tau_prev,
    bool has_prev,
    const Eigen::Matrix<double, 7, 1>& tau_max,
    double max_torque_rate_nm_per_step) {
  Eigen::Matrix<double, 7, 1> tau_out;
  const double max_step = std::max(0.0, max_torque_rate_nm_per_step);

  for (int i = 0; i < 7; ++i) {
    const double lim =
        std::isfinite(tau_max[i]) ? std::max(0.0, tau_max[i]) : 0.0;
    const double prev_i =
        (has_prev && std::isfinite(tau_prev[i])) ? tau_prev[i] : 0.0;
    const double raw_i = std::isfinite(tau_raw[i]) ? tau_raw[i] : prev_i;

    if (!has_prev) {
      tau_out[i] = std::clamp(raw_i, -lim, lim);
    } else {
      const double lo = std::max(-lim, prev_i - max_step);
      const double hi = std::min(lim, prev_i + max_step);
      if (lo <= hi) {
        tau_out[i] = std::clamp(raw_i, lo, hi);
      } else {
        // Safe fallback if prev_i was somehow outside [-lim, +lim]:
        // clamp to the nearest legal amplitude bound instead of UB in std::clamp.
        tau_out[i] = std::clamp(prev_i, -lim, lim);
      }
    }
  }
  return tau_out;
}

inline CompliantOscStepOutput computeCompliantOscStep(
    const CompliantOscStepInput& in,
    const PandaCompliantOscControllerParams& params,
    CompliantOscStepState& state,
    double dt = kDefaultDt) {
  using Matrix6d = Eigen::Matrix<double, 6, 6>;
  using Vector7d = Eigen::Matrix<double, 7, 1>;

  CompliantOscStepOutput out;

  // 1. Custom TCP pose, space Jacobian, and shifted external wrench.
  out.tcp_pose = computeTcpPose(
      in.O_T_EE, params.tcp_offset_pos, params.tcp_offset_quat);
  const Eigen::Vector3d current_pos =
      out.tcp_pose.position - in.pose_offset_pos;
  const Eigen::Quaterniond current_quat = out.tcp_pose.orientation;
  const Eigen::Matrix<double, 6, 7> J_tcp = computeTcpZeroJacobian(
      in.J_ee, out.tcp_pose.R_O_ee, params.tcp_offset_pos);
  out.external_wrench_tcp = shiftWrenchToTcp(
      in.O_F_ext_ee, out.tcp_pose.R_O_ee, params.tcp_offset_pos);

  const Eigen::Quaterniond q_off_norm =
      safeNormalizedQuaternion(params.tcp_offset_quat);
  const bool tcp_changed =
      state.initialized &&
      (params.tcp_offset_version != state.last_tcp_offset_version ||
       (params.tcp_offset_pos - state.last_tcp_offset_pos).norm() > 1e-12 ||
       q_off_norm.angularDistance(
           safeNormalizedQuaternion(state.last_tcp_offset_quat)) > 1e-12);

  if (!state.initialized) {
    state.filtered_pos = current_pos;
    state.filtered_quat = current_quat;
    state.integral_wrench.setZero();
    state.last_tcp_offset_pos = params.tcp_offset_pos;
    state.last_tcp_offset_quat = q_off_norm;
    state.last_tcp_offset_version = params.tcp_offset_version;
    state.last_reset_integral_seq = params.reset_integral_seq;
    state.initialized = true;
    out.tcp_resynced = true;
  } else if (tcp_changed) {
    // Re-sync filtered target to current TCP pose for zero jump on TCP switch,
    // and shift integral moment so J_tcp^T * I_f stays continuous.
    const Eigen::Vector3d r_old =
        out.tcp_pose.R_O_ee * state.last_tcp_offset_pos;
    const Eigen::Vector3d r_new = out.tcp_pose.lever_arm_O;
    state.integral_wrench.tail<3>() +=
        (r_old - r_new).cross(state.integral_wrench.head<3>());
    clampIntegralWrench(
        state.integral_wrench, params.i_clamp_force, params.i_clamp_torque);

    state.filtered_pos = current_pos;
    state.filtered_quat = current_quat;
    state.last_tcp_offset_pos = params.tcp_offset_pos;
    state.last_tcp_offset_quat = q_off_norm;
    state.last_tcp_offset_version = params.tcp_offset_version;
    out.tcp_resynced = true;
  }

  if (params.reset_integral_seq != state.last_reset_integral_seq) {
    state.integral_wrench.setZero();
    state.last_reset_integral_seq = params.reset_integral_seq;
  }

  // 2. 1 kHz target smoothing (EMA + SLERP).
  if (!out.tcp_resynced) {
    smoothTargetPose(
        state.filtered_pos,
        state.filtered_quat,
        in.desired_pos,
        in.desired_quat,
        params.filter_alpha_pos,
        params.filter_alpha_rot);
  }

  // 3. SERL per-axis error clipping.
  out.error_raw = computePoseError(
      current_pos, current_quat, state.filtered_pos, state.filtered_quat);
  const ClippedErrorResult clipped = clipPoseError(
      out.error_raw, params.error_clip_pos, params.error_clip_rot);
  out.error_clipped = clipped.error_clipped;
  out.error_was_clipped = clipped.any_clipped;

  // 4. Contact-gated clamped conditional Cartesian integral.
  const IntegralUpdateResult int_res = updateContactGatedIntegral(
      state.integral_wrench,
      out.error_clipped,
      out.error_was_clipped,
      out.external_wrench_tcp,
      params,
      dt);
  out.integral_wrench = state.integral_wrench;
  out.integral_active = int_res.integrating;
  out.in_contact = int_res.in_contact;

  // 5. Regularized operational inertia, sqrtDesign damping, dynamically
  //    consistent nullspace projection, and Coriolis compensation.
  const OperationalSpaceDynamics dyn = computeOperationalSpaceDynamics(
      J_tcp, in.mass, params.operational_inertia_reg);
  const Matrix6d K_sym = 0.5 * (params.stiffness + params.stiffness.transpose());
  const Matrix6d D_x = sqrtDesign<6>(dyn.lambda, K_sym, params.damping_ratio);
  const Vector7d tau_task = J_tcp.transpose() *
      (-K_sym * out.error_clipped - D_x * (J_tcp * in.dq) +
       state.integral_wrench);

  const double kn = std::max(0.0, params.nullspace_stiffness);
  const Vector7d tau_null = dyn.nullspace_projector *
      (kn * (in.desired_q_n - in.q) - (2.0 * std::sqrt(kn)) * in.dq);

  out.tau_raw = tau_task + tau_null + in.coriolis;

  // 6. Torque amplitude + torque-rate intersection limiter.
  out.tau = limitTorqueAndRate(
      out.tau_raw,
      state.prev_tau,
      state.has_prev_tau,
      params.tau_max,
      params.max_torque_rate_nm_per_step);
  state.prev_tau = out.tau;
  state.has_prev_tau = true;

  return out;
}

}  // namespace compliant_osc

class alignas(PandaControllerBase<PandaCompliantOscControllerParams,
                                  PandaCompliantOscControllerPose>)
    ComlessPandaCompliantOscController
    : public virtual PandaControllerBase<PandaCompliantOscControllerParams,
                                         PandaCompliantOscControllerPose> {
 public:
  virtual ~ComlessPandaCompliantOscController();

  const std::string& paramPrefix() const { return param_prefix_; }

 protected:
  std::mutex param_write_mutex_;

 private:
  bool initImpl(
      const std::vector<RobotData*>& robot_data,
      rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
      std::string name,
      std::string resource) override final;
  void startImpl() override final;
  void stopImpl() override final;
  void computeTauImpl(
      const std::vector<std::array<double, 7>*>& tau,
      const PandaCompliantOscControllerPose& desired,
      const PandaCompliantOscControllerParams& p) override final;
  PandaCompliantOscControllerParams defaultParameters() override final;
  PandaCompliantOscControllerPose getCurrentPoseImpl() override final;
  bool hasOffsetImpl() override final;
  void resetOffset() override final;

  rcl_interfaces::msg::SetParametersResult onSetParametersCallback(
      const std::vector<rclcpp::Parameter>& parameters);
  bool applySingleParameter(
      const std::string& short_name,
      const rclcpp::Parameter& param,
      PandaCompliantOscControllerParams& target,
      bool& tcp_changed,
      std::string& reason) const;

  compliant_osc::CompliantOscStepState osc_state_;
  std::string param_prefix_;
  std::string fallback_prefix_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      param_cb_handle_;
};

}  // namespace panda_controllers
