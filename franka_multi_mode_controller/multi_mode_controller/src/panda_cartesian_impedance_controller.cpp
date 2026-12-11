#include <multi_mode_controller/controllers/panda_cartesian_impedance_controller.h>

#include <cmath>

#include <multi_mode_controller/utils/controller_factory.h>

using namespace panda_controllers;
using Eigen::Vector3d;
using Eigen::Quaterniond;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Pose = PandaCartesianImpedanceControllerPose;
using Parameters = PandaCartesianImpedanceControllerParams;
using GoalMsg = multi_mode_control_msgs::msg::CartesianImpedanceGoal;
using ConfigRequest = multi_mode_control_msgs::srv::SetCartesianImpedance::Request;
using ConfigResponse = multi_mode_control_msgs::srv::SetCartesianImpedance::Response;
using Controller = PandaCartesianImpedanceController;


static auto registration = ControllerFactory::registerClass<Controller>(
    "panda_cartesian_impedance_controller");


bool Controller::desiredPoseCallbackImpl(Pose& p_d, 
                                         const Pose& p,
                                         const GoalMsg& msg) {
  auto& clk = *PandaControllerBase<Parameters, Pose>::node_->get_clock();
  const auto& logger = PandaControllerBase<Parameters, Pose>::node_->get_logger();

  if (!std::isfinite(msg.pose.position.x) || !std::isfinite(msg.pose.position.y) ||
      !std::isfinite(msg.pose.position.z) || !std::isfinite(msg.pose.orientation.w) ||
      !std::isfinite(msg.pose.orientation.x) || !std::isfinite(msg.pose.orientation.y) ||
      !std::isfinite(msg.pose.orientation.z)) {
    RCLCPP_WARN_THROTTLE(logger, clk, 1000, "panda_cartesian_impedance_controller: Discarding "
        "target pose containing non-finite position or orientation.");
    return false;
  }
  for (std::size_t i = 0; i < 7; ++i) {
    if (!std::isfinite(msg.q_n[i])) {
      RCLCPP_WARN_THROTTLE(logger, clk, 1000, "panda_cartesian_impedance_controller: Discarding "
          "target pose containing non-finite nullspace joint q_n[%zu].", i);
      return false;
    }
  }

  p_d.position = Vector3d(msg.pose.position.x, msg.pose.position.y,
                          msg.pose.position.z);
  const double pos_diff =
      (p_d.position + PandaControllerBase<Parameters, Pose>::getOffset().position - p.position).norm();
  if (pos_diff > 0.1) {
    RCLCPP_WARN_THROTTLE(logger, clk, 1000, "panda_cartesian_impedance_controller: Discarding "
        "target pose that is too far away from current pose (%f m, allowed "
        "maximum is 0.1 m).", pos_diff);
    return false;
  }

  p_d.orientation = Quaterniond(msg.pose.orientation.w, msg.pose.orientation.x,
                                msg.pose.orientation.y, msg.pose.orientation.z);
  if (p_d.orientation.norm() <= 1e-6) {
    RCLCPP_WARN_THROTTLE(logger, clk, 1000, "panda_cartesian_impedance_controller: Discarding "
        "target pose with near-zero quaternion norm.");
    return false;
  }
  p_d.orientation.normalize();
  if (p.orientation.angularDistance(p_d.orientation) > 0.15) {
    RCLCPP_WARN_THROTTLE(logger, clk, 1000, "panda_cartesian_impedance_controller: Discarding "
        "target pose that rotates too far away from current pose (%f rad, "
        "allowed maximum is 0.15 rad).",
        p.orientation.angularDistance(p_d.orientation));
    return false;
  }
  p_d.q_n = Eigen::Map<const Vector7d>(msg.q_n.data());
  return true;
}

bool Controller::setParametersCallbackImpl(Parameters& p_d, const Parameters& /*p*/,
            const std::shared_ptr<ConfigRequest>& request, const std::shared_ptr<ConfigResponse>& /*response*/) {
  const auto& logger = PandaControllerBase<Parameters, Pose>::node_->get_logger();

  for (std::size_t i = 0; i < 36; ++i) {
    if (!std::isfinite(request->stiffness[i])) {
      RCLCPP_WARN(logger, "panda_cartesian_impedance_controller: Rejecting non-finite stiffness.");
      return false;
    }
  }
  for (std::size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(request->damping_ratio[i]) ||
        request->damping_ratio[i] < 0.0 || request->damping_ratio[i] > 2.0) {
      RCLCPP_WARN(logger, "panda_cartesian_impedance_controller: Rejecting out-of-range damping_ratio[%zu]=%f (allowed [0, 2]).",
                  i, request->damping_ratio[i]);
      return false;
    }
  }
  if (!std::isfinite(request->nullspace_stiffness) ||
      request->nullspace_stiffness < 0.0 || request->nullspace_stiffness > 100.0) {
    RCLCPP_WARN(logger, "panda_cartesian_impedance_controller: Rejecting out-of-range nullspace_stiffness=%f (allowed [0, 100]).",
                request->nullspace_stiffness);
    return false;
  }

  Matrix6d K(request->stiffness.data());
  if ((K - K.transpose()).cwiseAbs().maxCoeff() > 1e-6) {
    RCLCPP_WARN(logger, "panda_cartesian_impedance_controller: Rejecting asymmetric stiffness matrix.");
    return false;
  }
  for (int i = 0; i < 3; ++i) {
    if (K(i, i) < 0.0 || K(i, i) > 3000.0) {
      RCLCPP_WARN(logger, "panda_cartesian_impedance_controller: Rejecting translational stiffness K(%d,%d)=%f (allowed [0, 3000]).",
                  i, i, K(i, i));
      return false;
    }
  }
  for (int i = 3; i < 6; ++i) {
    if (K(i, i) < 0.0 || K(i, i) > 300.0) {
      RCLCPP_WARN(logger, "panda_cartesian_impedance_controller: Rejecting rotational stiffness K(%d,%d)=%f (allowed [0, 300]).",
                  i, i, K(i, i));
      return false;
    }
  }

  p_d.stiffness = K;
  p_d.damping_ratio = Vector6d(request->damping_ratio.data());
  p_d.nullspace_stiffness = request->nullspace_stiffness;
  return true;
}
