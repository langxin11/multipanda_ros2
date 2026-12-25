#include <multi_mode_controller/controllers/panda_compliant_osc_controller.h>

#include <cmath>
#include <mutex>
#include <string>

#include <multi_mode_controller/utils/controller_factory.h>

namespace panda_controllers {

namespace {

using Vector3d = Eigen::Vector3d;
using Quaterniond = Eigen::Quaterniond;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;

void setReason(std::string* out, const std::string& msg) {
  if (out != nullptr) {
    *out = msg;
  }
}

}  // namespace

[[maybe_unused]] static auto compliant_osc_registration =
    ControllerFactory::registerClass<PandaCompliantOscController>(
        "panda_compliant_osc_controller");

bool PandaCompliantOscController::parseDesiredPose(
    Pose& p_d,
    const GoalMsg& msg,
    std::string* reject_reason) {
  if (!std::isfinite(msg.pose.position.x) ||
      !std::isfinite(msg.pose.position.y) ||
      !std::isfinite(msg.pose.position.z) ||
      !std::isfinite(msg.pose.orientation.w) ||
      !std::isfinite(msg.pose.orientation.x) ||
      !std::isfinite(msg.pose.orientation.y) ||
      !std::isfinite(msg.pose.orientation.z)) {
    setReason(
        reject_reason,
        "Discarding target pose containing non-finite position or orientation.");
    return false;
  }

  for (std::size_t i = 0; i < 7; ++i) {
    if (!std::isfinite(msg.q_n[i])) {
      setReason(
          reject_reason,
          "Discarding target pose containing non-finite nullspace joint q_n[" +
              std::to_string(i) + "].");
      return false;
    }
  }

  Quaterniond q(
      msg.pose.orientation.w,
      msg.pose.orientation.x,
      msg.pose.orientation.y,
      msg.pose.orientation.z);
  if (q.norm() <= compliant_osc::kMinQuatNorm) {
    setReason(
        reject_reason,
        "Discarding target pose with near-zero quaternion norm.");
    return false;
  }
  q.normalize();

  // Do NOT discard large valid finite target poses (> 0.1 m or > 0.15 rad):
  // 1 kHz EMA/SLERP target smoothing + SERL per-axis error clipping +
  // torque/rate limiting bound forces and torque rates safely.
  p_d.position = Vector3d(
      msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
  p_d.orientation = q;
  p_d.q_n = Eigen::Map<const Vector7d>(msg.q_n.data());
  return true;
}

bool PandaCompliantOscController::applyImpedanceServiceRequest(
    Parameters& p_d,
    const Parameters& current,
    const ServiceParameter::Request& req,
    std::string* reject_reason) {
  for (std::size_t i = 0; i < 36; ++i) {
    if (!std::isfinite(req.stiffness[i])) {
      setReason(reject_reason, "Rejecting non-finite stiffness.");
      return false;
    }
  }
  for (std::size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(req.damping_ratio[i]) ||
        req.damping_ratio[i] < compliant_osc::kMinDampingRatio ||
        req.damping_ratio[i] > compliant_osc::kMaxDampingRatio) {
      setReason(
          reject_reason,
          "Rejecting out-of-range damping_ratio[" + std::to_string(i) +
              "] (allowed [0.2, 2.0]).");
      return false;
    }
  }
  if (!std::isfinite(req.nullspace_stiffness) ||
      req.nullspace_stiffness < 0.0 ||
      req.nullspace_stiffness > compliant_osc::kMaxNullspaceStiffness) {
    setReason(
        reject_reason,
        "Rejecting out-of-range nullspace_stiffness (allowed [0, 100]).");
    return false;
  }

  const Matrix6d K(req.stiffness.data());
  if ((K - K.transpose()).cwiseAbs().maxCoeff() > 1e-6) {
    setReason(reject_reason, "Rejecting asymmetric stiffness matrix.");
    return false;
  }
  for (int i = 0; i < 3; ++i) {
    if (K(i, i) < 0.0 || K(i, i) > compliant_osc::kMaxTransStiffness) {
      setReason(
          reject_reason,
          "Rejecting translational stiffness K(" + std::to_string(i) + "," +
              std::to_string(i) + ") (allowed [0, 3000]).");
      return false;
    }
  }
  for (int i = 3; i < 6; ++i) {
    if (K(i, i) < 0.0 || K(i, i) > compliant_osc::kMaxRotStiffness) {
      setReason(
          reject_reason,
          "Rejecting rotational stiffness K(" + std::to_string(i) + "," +
              std::to_string(i) + ") (allowed [0, 300]).");
      return false;
    }
  }

  const Matrix6d K_sym = 0.5 * (K + K.transpose());
  Eigen::SelfAdjointEigenSolver<Matrix6d> es(K_sym);
  if (es.info() != Eigen::Success || es.eigenvalues().minCoeff() < -1e-6) {
    setReason(reject_reason, "Rejecting non-positive-semidefinite stiffness matrix.");
    return false;
  }

  // Preserve all compliant-OSC dynamic parameters (TCP offset, filter, clipping,
  // contact-gated integral, torque rate limit, etc.).
  p_d = current;
  p_d.stiffness = K_sym;
  p_d.damping_ratio = Vector6d(req.damping_ratio.data());
  p_d.nullspace_stiffness = req.nullspace_stiffness;
  return true;
}

bool PandaCompliantOscController::desiredPoseCallbackImpl(
    Pose& p_d,
    const Pose& /*p*/,
    const GoalMsg& msg) {
  std::string reason;
  if (!parseDesiredPose(p_d, msg, &reason)) {
    if (node_) {
      auto& clk = *node_->get_clock();
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(),
          clk,
          1000,
          "panda_compliant_osc_controller: %s",
          reason.c_str());
    }
    return false;
  }
  return true;
}

bool PandaCompliantOscController::setParametersCallbackImpl(
    Parameters& p_d,
    const Parameters& /*p*/,
    const ServiceParameter::Request::SharedPtr& req,
    const ServiceParameter::Response::SharedPtr& /*res*/) {
  if (!req) {
    return false;
  }
  std::lock_guard<std::mutex> lock(param_write_mutex_);
  const Parameters latest = this->getParametersBuffered();
  std::string reason;
  if (!applyImpedanceServiceRequest(p_d, latest, *req, &reason)) {
    if (node_) {
      RCLCPP_WARN(
          node_->get_logger(),
          "panda_compliant_osc_controller: %s",
          reason.c_str());
    }
    return false;
  }
  return true;
}

}  // namespace panda_controllers
