#include <multi_mode_controller/controllers/comless_panda_compliant_osc_controller.h>

#include <cmath>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <multi_mode_controller/utils/controller_factory.h>

namespace panda_controllers {

namespace {

using Pose = PandaCompliantOscControllerPose;
using Params = PandaCompliantOscControllerParams;
using Vector3d = Eigen::Vector3d;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix7d = Eigen::Matrix<double, 7, 7>;

std::string sanitizeResource(std::string resource) {
  std::size_t pos = 0;
  while ((pos = resource.find('&', pos)) != std::string::npos) {
    resource.replace(pos, 1, "_and_");
    pos += 5;
  }
  return resource;
}

bool extractDouble(const rclcpp::Parameter& param, double& out, std::string& reason) {
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    out = param.as_double();
  } else if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    out = static_cast<double>(param.as_int());
  } else {
    reason = "Parameter '" + param.get_name() + "' must be a floating-point number.";
    return false;
  }
  if (!std::isfinite(out)) {
    reason = "Parameter '" + param.get_name() + "' must be finite.";
    return false;
  }
  return true;
}

bool extractDoubleArray(
    const rclcpp::Parameter& param,
    std::size_t expected_size,
    std::vector<double>& out,
    std::string& reason) {
  out.clear();
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    out = param.as_double_array();
  } else if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    const auto ints = param.as_integer_array();
    out.reserve(ints.size());
    for (const auto v : ints) {
      out.push_back(static_cast<double>(v));
    }
  } else {
    reason = "Parameter '" + param.get_name() + "' must be a numeric array.";
    return false;
  }
  if (out.size() != expected_size) {
    reason = "Parameter '" + param.get_name() + "' must have length " +
             std::to_string(expected_size) + " (got " +
             std::to_string(out.size()) + ").";
    return false;
  }
  for (std::size_t i = 0; i < out.size(); ++i) {
    if (!std::isfinite(out[i])) {
      reason = "Parameter '" + param.get_name() + "' element [" +
               std::to_string(i) + "] must be finite.";
      return false;
    }
  }
  return true;
}

template <typename T>
void declareDynamicParam(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    const std::string& full_name,
    const T& default_value) {
  rcl_interfaces::msg::ParameterDescriptor desc;
  desc.dynamic_typing = true;
  node->declare_parameter(full_name, rclcpp::ParameterValue(default_value), desc);
}

}  // namespace

[[maybe_unused]] static auto comless_compliant_osc_registration =
    ControllerFactory::registerClass<ComlessPandaCompliantOscController>(
        "comless_panda_compliant_osc_controller");

ComlessPandaCompliantOscController::~ComlessPandaCompliantOscController() {
  if (node_ && param_cb_handle_) {
    try {
      node_->remove_on_set_parameters_callback(param_cb_handle_.get());
    } catch (...) {
      // Ignore shutdown races during node teardown.
    }
    param_cb_handle_.reset();
  }
}

Params ComlessPandaCompliantOscController::defaultParameters() {
  return Params::defaults();
}

bool ComlessPandaCompliantOscController::applySingleParameter(
    const std::string& short_name,
    const rclcpp::Parameter& param,
    Params& target,
    bool& tcp_changed,
    std::string& reason) const {
  if (short_name == "tcp_offset_xyz") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 3, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (std::abs(vals[i]) > compliant_osc::kMaxTcpOffsetAxis) {
        reason = "tcp_offset_xyz[" + std::to_string(i) + "] out of range [-1.0, 1.0] m.";
        return false;
      }
    }
    const Vector3d new_pos(vals[0], vals[1], vals[2]);
    if ((new_pos - target.tcp_offset_pos).norm() > 1e-12) {
      tcp_changed = true;
    }
    target.tcp_offset_pos = new_pos;
    return true;
  }

  if (short_name == "tcp_offset_quat_wxyz") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 4, vals, reason)) {
      return false;
    }
    Eigen::Quaterniond q(vals[0], vals[1], vals[2], vals[3]);
    if (q.norm() <= compliant_osc::kMinQuatNorm) {
      reason = "tcp_offset_quat_wxyz has near-zero norm.";
      return false;
    }
    q.normalize();
    if (q.angularDistance(
            compliant_osc::safeNormalizedQuaternion(target.tcp_offset_quat)) > 1e-12) {
      tcp_changed = true;
    }
    target.tcp_offset_quat = q;
    return true;
  }

  if (short_name == "filter_alpha_pos") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v < compliant_osc::kMinFilterAlpha || v > compliant_osc::kMaxFilterAlpha) {
      reason = "filter_alpha_pos must be in [0.001, 1.0].";
      return false;
    }
    target.filter_alpha_pos = v;
    return true;
  }

  if (short_name == "filter_alpha_rot") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v < compliant_osc::kMinFilterAlpha || v > compliant_osc::kMaxFilterAlpha) {
      reason = "filter_alpha_rot must be in [0.001, 1.0].";
      return false;
    }
    target.filter_alpha_rot = v;
    return true;
  }

  if (short_name == "error_clip_pos") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 3, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (vals[i] < 0.0 || vals[i] > compliant_osc::kMaxErrorClipPos) {
        reason = "error_clip_pos[" + std::to_string(i) + "] must be in [0.0, 0.05] m.";
        return false;
      }
    }
    target.error_clip_pos = Vector3d(vals[0], vals[1], vals[2]);
    return true;
  }

  if (short_name == "error_clip_rot") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 3, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (vals[i] < 0.0 || vals[i] > compliant_osc::kMaxErrorClipRot) {
        reason = "error_clip_rot[" + std::to_string(i) + "] must be in [0.0, 0.35] rad.";
        return false;
      }
    }
    target.error_clip_rot = Vector3d(vals[0], vals[1], vals[2]);
    return true;
  }

  if (short_name == "enable_integral") {
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
      reason = "enable_integral must be a boolean.";
      return false;
    }
    target.enable_integral = param.as_bool();
    return true;
  }

  if (short_name == "ki_pos") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 3, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (vals[i] < 0.0 || vals[i] > compliant_osc::kMaxKiPos) {
        reason = "ki_pos[" + std::to_string(i) + "] must be in [0.0, 800.0].";
        return false;
      }
    }
    target.ki_pos = Vector3d(vals[0], vals[1], vals[2]);
    return true;
  }

  if (short_name == "ki_rot") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 3, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (vals[i] < 0.0 || vals[i] > compliant_osc::kMaxKiRot) {
        reason = "ki_rot[" + std::to_string(i) + "] must be in [0.0, 40.0].";
        return false;
      }
    }
    target.ki_rot = Vector3d(vals[0], vals[1], vals[2]);
    return true;
  }

  if (short_name == "i_clamp_force") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v < 0.0 || v > compliant_osc::kMaxIClampForce) {
      reason = "i_clamp_force must be in [0.0, 15.0] N.";
      return false;
    }
    target.i_clamp_force = v;
    return true;
  }

  if (short_name == "i_clamp_torque") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v < 0.0 || v > compliant_osc::kMaxIClampTorque) {
      reason = "i_clamp_torque must be in [0.0, 3.0] Nm.";
      return false;
    }
    target.i_clamp_torque = v;
    return true;
  }

  if (short_name == "contact_force_threshold") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v <= 0.0 || v > compliant_osc::kMaxContactForceThreshold) {
      reason = "contact_force_threshold must be in (0.0, 100.0] N.";
      return false;
    }
    target.contact_force_threshold = v;
    return true;
  }

  if (short_name == "contact_torque_threshold") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v <= 0.0 || v > compliant_osc::kMaxContactTorqueThreshold) {
      reason = "contact_torque_threshold must be in (0.0, 50.0] Nm.";
      return false;
    }
    target.contact_torque_threshold = v;
    return true;
  }

  if (short_name == "integral_decay_rate") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v < 0.0 || v > compliant_osc::kMaxIntegralDecayRate) {
      reason = "integral_decay_rate must be in [0.0, 100.0] 1/s.";
      return false;
    }
    target.integral_decay_rate = v;
    return true;
  }

  if (short_name == "reset_integral") {
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
      reason = "reset_integral must be a boolean.";
      return false;
    }
    if (param.as_bool()) {
      ++target.reset_integral_seq;
    }
    return true;
  }

  if (short_name == "k_xyz") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 3, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (vals[i] < 0.0 || vals[i] > compliant_osc::kMaxTransStiffness) {
        reason = "k_xyz[" + std::to_string(i) + "] must be in [0.0, 3000.0] N/m.";
        return false;
      }
    }
    target.stiffness.topLeftCorner<3, 3>() =
        Vector3d(vals[0], vals[1], vals[2]).asDiagonal();
    target.stiffness.topRightCorner<3, 3>().setZero();
    target.stiffness.bottomLeftCorner<3, 3>().setZero();
    return true;
  }

  if (short_name == "k_rpy") {
    std::vector<double> vals;
    if (!extractDoubleArray(param, 3, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (vals[i] < 0.0 || vals[i] > compliant_osc::kMaxRotStiffness) {
        reason = "k_rpy[" + std::to_string(i) + "] must be in [0.0, 300.0] Nm/rad.";
        return false;
      }
    }
    target.stiffness.bottomRightCorner<3, 3>() =
        Vector3d(vals[0], vals[1], vals[2]).asDiagonal();
    target.stiffness.topRightCorner<3, 3>().setZero();
    target.stiffness.bottomLeftCorner<3, 3>().setZero();
    return true;
  }

  if (short_name == "damping_ratio") {
    if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
        param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      double v = 0.0;
      if (!extractDouble(param, v, reason)) {
        return false;
      }
      if (v < compliant_osc::kMinDampingRatio ||
          v > compliant_osc::kMaxDampingRatio) {
        reason = "damping_ratio must be in [0.2, 2.0].";
        return false;
      }
      target.damping_ratio = Vector6d::Constant(v);
      return true;
    }
    std::vector<double> vals;
    if (!extractDoubleArray(param, 6, vals, reason)) {
      return false;
    }
    for (std::size_t i = 0; i < 6; ++i) {
      if (vals[i] < compliant_osc::kMinDampingRatio ||
          vals[i] > compliant_osc::kMaxDampingRatio) {
        reason = "damping_ratio[" + std::to_string(i) + "] must be in [0.2, 2.0].";
        return false;
      }
      target.damping_ratio[static_cast<Eigen::Index>(i)] = vals[i];
    }
    return true;
  }

  if (short_name == "nullspace_stiffness") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v < 0.0 || v > compliant_osc::kMaxNullspaceStiffness) {
      reason = "nullspace_stiffness must be in [0.0, 100.0].";
      return false;
    }
    target.nullspace_stiffness = v;
    return true;
  }

  if (short_name == "operational_inertia_reg") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v < compliant_osc::kMinOperationalInertiaReg ||
        v > compliant_osc::kMaxOperationalInertiaReg) {
      reason = "operational_inertia_reg must be in [1e-8, 1.0].";
      return false;
    }
    target.operational_inertia_reg = v;
    return true;
  }

  if (short_name == "max_torque_rate_nm_per_step") {
    double v = 0.0;
    if (!extractDouble(param, v, reason)) {
      return false;
    }
    if (v <= 0.0 || v > compliant_osc::kMaxTorqueRateNmPerStep) {
      reason = "max_torque_rate_nm_per_step must be in (0.0, 0.95] Nm/ms.";
      return false;
    }
    target.max_torque_rate_nm_per_step = v;
    return true;
  }

  // Unknown sub-parameter under our prefix is ignored cleanly.
  return true;
}

bool ComlessPandaCompliantOscController::initImpl(
    const std::vector<RobotData*>& /*robot_data*/,
    rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    std::string name,
    std::string resource) {
  osc_state_.reset();

  const std::string sanitized = sanitizeResource(resource);
  param_prefix_.clear();
  if (!sanitized.empty()) {
    param_prefix_ += sanitized + ".";
  }
  if (!name.empty()) {
    param_prefix_ += name + ".";
  }
  fallback_prefix_ = name.empty() ? std::string() : (name + ".");

  if (!node) {
    return true;
  }

  const Params defaults = defaultParameters();
  Params initial = defaults;

  auto init_param = [&](const std::string& short_name, const auto& default_val) -> bool {
    const std::string full_name = param_prefix_ + short_name;
    const std::string fallback_name =
        (!fallback_prefix_.empty() && fallback_prefix_ != param_prefix_)
            ? (fallback_prefix_ + short_name)
            : std::string();

    if (node->has_parameter(full_name)) {
      bool tcp_changed = false;
      std::string reason;
      if (!applySingleParameter(
              short_name, node->get_parameter(full_name), initial, tcp_changed, reason)) {
        RCLCPP_ERROR(
            node->get_logger(),
            "%s: Invalid initial parameter '%s': %s",
            name_.c_str(),
            full_name.c_str(),
            reason.c_str());
        return false;
      }
      return true;
    }

    if (!fallback_name.empty() && node->has_parameter(fallback_name)) {
      const auto fallback_param = node->get_parameter(fallback_name);
      bool tcp_changed = false;
      std::string reason;
      if (!applySingleParameter(
              short_name, fallback_param, initial, tcp_changed, reason)) {
        RCLCPP_ERROR(
            node->get_logger(),
            "%s: Invalid initial fallback parameter '%s': %s",
            name_.c_str(),
            fallback_name.c_str(),
            reason.c_str());
        return false;
      }
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.dynamic_typing = true;
      node->declare_parameter(full_name, fallback_param.get_parameter_value(), desc);
      return true;
    }

    declareDynamicParam(node, full_name, default_val);
    return true;
  };

  const auto vec3_param = [](const Vector3d& v) {
    return std::vector<double>{v[0], v[1], v[2]};
  };
  const std::vector<double> default_quat_wxyz{
      defaults.tcp_offset_quat.w(),
      defaults.tcp_offset_quat.x(),
      defaults.tcp_offset_quat.y(),
      defaults.tcp_offset_quat.z()};
  const std::vector<double> default_k_xyz{
      defaults.stiffness(0, 0),
      defaults.stiffness(1, 1),
      defaults.stiffness(2, 2)};
  const std::vector<double> default_k_rpy{
      defaults.stiffness(3, 3),
      defaults.stiffness(4, 4),
      defaults.stiffness(5, 5)};
  const std::vector<double> default_damping_ratio{
      defaults.damping_ratio[0], defaults.damping_ratio[1],
      defaults.damping_ratio[2], defaults.damping_ratio[3],
      defaults.damping_ratio[4], defaults.damping_ratio[5]};

  const bool ok =
      init_param("tcp_offset_xyz", vec3_param(defaults.tcp_offset_pos)) &&
      init_param("tcp_offset_quat_wxyz", default_quat_wxyz) &&
      init_param("filter_alpha_pos", defaults.filter_alpha_pos) &&
      init_param("filter_alpha_rot", defaults.filter_alpha_rot) &&
      init_param("error_clip_pos", vec3_param(defaults.error_clip_pos)) &&
      init_param("error_clip_rot", vec3_param(defaults.error_clip_rot)) &&
      init_param("enable_integral", defaults.enable_integral) &&
      init_param("ki_pos", vec3_param(defaults.ki_pos)) &&
      init_param("ki_rot", vec3_param(defaults.ki_rot)) &&
      init_param("i_clamp_force", defaults.i_clamp_force) &&
      init_param("i_clamp_torque", defaults.i_clamp_torque) &&
      init_param("contact_force_threshold", defaults.contact_force_threshold) &&
      init_param("contact_torque_threshold", defaults.contact_torque_threshold) &&
      init_param("integral_decay_rate", defaults.integral_decay_rate) &&
      init_param("reset_integral", false) &&
      init_param("k_xyz", default_k_xyz) &&
      init_param("k_rpy", default_k_rpy) &&
      init_param("damping_ratio", default_damping_ratio) &&
      init_param("nullspace_stiffness", defaults.nullspace_stiffness) &&
      init_param("operational_inertia_reg", defaults.operational_inertia_reg) &&
      init_param("max_torque_rate_nm_per_step", defaults.max_torque_rate_nm_per_step);

  if (!ok) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(param_write_mutex_);
    setParametersBuffered(initial);
  }

  param_cb_handle_ = node->add_on_set_parameters_callback(
      std::bind(
          &ComlessPandaCompliantOscController::onSetParametersCallback,
          this,
          std::placeholders::_1));
  return true;
}

rcl_interfaces::msg::SetParametersResult
ComlessPandaCompliantOscController::onSetParametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  std::lock_guard<std::mutex> lock(param_write_mutex_);
  Params next = getParametersBuffered();
  bool any_matched = false;
  bool tcp_changed = false;

  for (const auto& param : parameters) {
    const std::string& full_name = param.get_name();
    std::string short_name;

    if (!param_prefix_.empty() &&
        full_name.compare(0, param_prefix_.size(), param_prefix_) == 0) {
      short_name = full_name.substr(param_prefix_.size());
    } else if (!fallback_prefix_.empty() &&
               fallback_prefix_ != param_prefix_ &&
               full_name.compare(0, fallback_prefix_.size(), fallback_prefix_) == 0) {
      short_name = full_name.substr(fallback_prefix_.size());
    } else {
      continue;
    }

    any_matched = true;
    std::string reason;
    if (!applySingleParameter(short_name, param, next, tcp_changed, reason)) {
      result.successful = false;
      result.reason = reason;
      return result;
    }
  }

  if (any_matched) {
    if (tcp_changed) {
      ++next.tcp_offset_version;
    }
    setParametersBuffered(next);
  }

  return result;
}

void ComlessPandaCompliantOscController::startImpl() {
  const Params active_params = getParametersBuffered();
  const Pose current = getCurrentPose();

  osc_state_.reset();
  osc_state_.initialized = true;
  osc_state_.filtered_pos = current.position - getOffset().position;
  osc_state_.filtered_quat =
      compliant_osc::safeNormalizedQuaternion(current.orientation);
  osc_state_.last_tcp_offset_pos = active_params.tcp_offset_pos;
  osc_state_.last_tcp_offset_quat =
      compliant_osc::safeNormalizedQuaternion(active_params.tcp_offset_quat);
  osc_state_.last_tcp_offset_version = active_params.tcp_offset_version;
  osc_state_.last_reset_integral_seq = active_params.reset_integral_seq;
}

void ComlessPandaCompliantOscController::stopImpl() {
  osc_state_.reset();
}

void ComlessPandaCompliantOscController::computeTauImpl(
    const std::vector<std::array<double, 7>*>& tau,
    const Pose& desired,
    const Params& p) {
  if (robot_data_.empty() || robot_data_[0] == nullptr ||
      tau.empty() || tau[0] == nullptr) {
    return;
  }

  const auto& state = robot_data_[0]->state();
  const Eigen::Map<const Eigen::Matrix4d> O_T_EE(state.O_T_EE.data());
  const Eigen::Map<const Eigen::Matrix<double, 6, 7>> J_ee(
      robot_data_[0]->eeZeroJacobian().data());
  const Eigen::Map<const Matrix7d> mass(robot_data_[0]->mass().data());
  const Eigen::Map<const Vector7d> coriolis(robot_data_[0]->coriolis().data());
  const Eigen::Map<const Vector7d> q(state.q.data());
  const Eigen::Map<const Vector7d> dq(state.dq.data());
  const Eigen::Map<const Vector6d> O_F_ext_ee(state.O_F_ext_hat_K.data());

  // Seed prev_tau on the first cycle after activation or hot controllet switch
  // from *tau[0] (zeroed on activate, or last gravity-free command on switch).
  if (!osc_state_.has_prev_tau) {
    const Eigen::Map<const Vector7d> last_cmd(tau[0]->data());
    if (last_cmd.allFinite()) {
      osc_state_.prev_tau = last_cmd.cwiseMax(-p.tau_max).cwiseMin(p.tau_max);
    } else {
      osc_state_.prev_tau.setZero();
    }
    osc_state_.has_prev_tau = true;
  }

  compliant_osc::CompliantOscStepInput step_in;
  step_in.O_T_EE = O_T_EE;
  step_in.J_ee = J_ee;
  step_in.mass = mass;
  step_in.coriolis = coriolis;
  step_in.q = q;
  step_in.dq = dq;
  step_in.O_F_ext_ee = O_F_ext_ee;
  step_in.desired_pos = desired.position;
  step_in.desired_quat = desired.orientation;
  step_in.desired_q_n = desired.q_n;
  step_in.pose_offset_pos = getOffset().position;

  const auto step_out = compliant_osc::computeCompliantOscStep(
      step_in, p, osc_state_, compliant_osc::kDefaultDt);

  if (step_out.tcp_resynced) {
    Pose synced_pose;
    synced_pose.position = step_out.tcp_pose.position - step_in.pose_offset_pos;
    synced_pose.orientation = step_out.tcp_pose.orientation;
    synced_pose.q_n = desired.q_n;
    setDesiredPoseBuffered(synced_pose);
  }

  for (std::size_t i = 0; i < 7; ++i) {
    (*tau[0])[i] = step_out.tau[static_cast<Eigen::Index>(i)];
  }
}

Pose ComlessPandaCompliantOscController::getCurrentPoseImpl() {
  Pose p;
  if (robot_data_.empty() || robot_data_[0] == nullptr) {
    return p;
  }
  const auto& state = robot_data_[0]->state();
  const Eigen::Map<const Eigen::Matrix4d> O_T_EE(state.O_T_EE.data());
  const Params params = getParametersBuffered();
  const auto tcp = compliant_osc::computeTcpPose(
      O_T_EE, params.tcp_offset_pos, params.tcp_offset_quat);
  p.position = tcp.position;
  p.orientation = tcp.orientation;
  p.q_n = Eigen::Map<const Vector7d>(state.q.data());
  return p;
}

bool ComlessPandaCompliantOscController::hasOffsetImpl() {
  return getOffset().position.norm() != 0.0;
}

void ComlessPandaCompliantOscController::resetOffset() {
  Pose p;
  p.position = Vector3d::Zero();
  p.orientation = Eigen::Quaterniond::Identity();
  p.q_n = Vector7d::Zero();
  setOffset(p);
}

}  // namespace panda_controllers
