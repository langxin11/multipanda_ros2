#pragma once

#include <string>

#include <multi_mode_control_msgs/msg/cartesian_impedance_goal.hpp>
#include <multi_mode_control_msgs/srv/set_cartesian_impedance.hpp>
#include <multi_mode_controller/base/panda_controller_ros_interface.h>
#include <multi_mode_controller/controllers/comless_panda_compliant_osc_controller.h>

namespace panda_controllers {

class alignas(PandaControllerBase<PandaCompliantOscControllerParams,
                                  PandaCompliantOscControllerPose>)
    PandaCompliantOscController
    : public virtual ComlessPandaCompliantOscController,
      public virtual ControllerRosInterface<
          multi_mode_control_msgs::srv::SetCartesianImpedance,
          multi_mode_control_msgs::msg::CartesianImpedanceGoal,
          PandaCompliantOscControllerParams,
          PandaCompliantOscControllerPose> {
 public:
  using GoalMsg = multi_mode_control_msgs::msg::CartesianImpedanceGoal;
  using ServiceParameter = multi_mode_control_msgs::srv::SetCartesianImpedance;
  using Pose = PandaCompliantOscControllerPose;
  using Parameters = PandaCompliantOscControllerParams;

  virtual ~PandaCompliantOscController() = default;

  static bool parseDesiredPose(
      Pose& p_d,
      const GoalMsg& msg,
      std::string* reject_reason = nullptr);

  static bool applyImpedanceServiceRequest(
      Parameters& p_d,
      const Parameters& current,
      const ServiceParameter::Request& req,
      std::string* reject_reason = nullptr);

 private:
  bool desiredPoseCallbackImpl(
      Pose& p_d,
      const Pose& p,
      const GoalMsg& msg) override final;

  bool setParametersCallbackImpl(
      Parameters& p_d,
      const Parameters& p,
      const ServiceParameter::Request::SharedPtr& req,
      const ServiceParameter::Response::SharedPtr& res) override final;
};

}  // namespace panda_controllers
