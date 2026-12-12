#include <gtest/gtest.h>

#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include "franka_example_controllers/comless/gravity_compensation_example_controller.hpp"
#include "franka_example_controllers/joint_state_reader.hpp"

namespace franka_example_controllers {

TEST(JointStateReader, RequiresCompleteFinitePairsForTheRequestedArm) {
  using hardware_interface::StateInterface;
  std::vector<StateInterface::SharedPtr> storage;
  std::vector<hardware_interface::LoanedStateInterface> interfaces;
  for (const auto& arm : {"panda2", "panda"}) {
    for (int i = 1; i <= 7; ++i) {
      for (const auto& field : {"position", "velocity"}) {
        hardware_interface::InterfaceInfo info;
        info.name = field;
        info.data_type = "double";
        auto state = std::make_shared<StateInterface>(hardware_interface::InterfaceDescription(
            std::string(arm) + "_joint" + std::to_string(i), info));
        const double sign = info.name == "position" ? 1.0 : -1.0;
        ASSERT_TRUE(state->set_value(sign * (i + (std::string(arm) == "panda" ? 0 : 10))));
        storage.push_back(state);
        interfaces.emplace_back(state);
      }
    }
  }
  Eigen::Matrix<double, 7, 1> q, dq;
  ASSERT_TRUE(readJointStates(interfaces, q, dq, "panda"));
  EXPECT_EQ(q[0], 1.0);
  EXPECT_EQ(dq[6], -7.0);
  {
    std::unique_lock lock(storage.back()->get_mutex());
    auto read = std::async(std::launch::async, [&] {
      return readJointStates(interfaces, q, dq, "panda");
    });
    EXPECT_FALSE(read.get());
  }
  q.setZero();
  dq.setZero();
  ASSERT_TRUE(storage.back()->set_value(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(readJointStates(interfaces, q, dq, "panda"));
  EXPECT_TRUE(q.isZero() && dq.isZero());
  interfaces.pop_back();
  EXPECT_FALSE(readJointStates(interfaces, q, dq, "panda"));
  EXPECT_TRUE(readJointStates(interfaces, q, dq));
  EXPECT_EQ(q[0], 11.0);
}

TEST(CommandInterface, PropagatesBusyInterfaceAndRecoversAfterRelease) {
  auto effort = std::make_shared<hardware_interface::CommandInterface>("panda_joint1", "effort");
  ASSERT_TRUE(effort->set_value(1.0));
  std::vector<hardware_interface::LoanedCommandInterface> commands;
  commands.emplace_back(effort, nullptr);
  GravityCompensationExampleController controller;
  controller.assign_interfaces(std::move(commands), {});
  const auto update = [&] { return controller.update(rclcpp::Time(0), rclcpp::Duration(0, 1000000)); };
  {
    // Hold the interface in another thread for the whole bounded retry loop.
    std::unique_lock lock(effort->get_mutex());
    EXPECT_EQ(std::async(std::launch::async, update).get(), controller_interface::return_type::ERROR);
  }
  EXPECT_EQ(effort->get_optional(), 1.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_EQ(effort->get_optional(), 0.0);
}

}  // namespace franka_example_controllers
