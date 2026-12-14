#include <gtest/gtest.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "multi_mode_controller/controllers/panda_cartesian_impedance_controller.h"
#include "multi_mode_controller/utils/controller_factory.h"

namespace panda_controllers {
namespace {

TEST(ControllerFactoryTest, CreatesAndDestroysAllRegisteredControllers) {
  const std::vector<std::string> controllers = {
      "comless_panda_cartesian_impedance_controller",
      "comless_dual_cartesian_impedance_controller",
      "comless_coupled_dual_cartesian_impedance_controller",
      "comless_panda_joint_impedance_controller",
      "comless_dual_joint_impedance_controller",
      "panda_cartesian_impedance_controller",
      "dual_cartesian_impedance_controller",
      "twin_cartesian_impedance_controller",
      "des_coupled_dual_cartesian_impedance_controller",
      "panda_joint_impedance_controller",
      "panda_joint_velocity_controller",
      "twin_joint_impedance_controller",
  };

  for (int attempt = 0; attempt < 4; ++attempt) {
    for (const auto& name : controllers) {
      auto controller = ControllerFactory::create(name);
      ASSERT_NE(controller, nullptr) << "Failed to create " << name;
      controller.reset();
    }
  }
}

TEST(ControllerFactoryTest, AlignsCartesianVirtualBaseSubobjects) {
  using CartesianRosInterface = ControllerRosInterface<
      multi_mode_control_msgs::srv::SetCartesianImpedance,
      multi_mode_control_msgs::msg::CartesianImpedanceGoal,
      PandaCartesianImpedanceControllerParams,
      PandaCartesianImpedanceControllerPose>;
  using CartesianBase = PandaControllerBase<
      PandaCartesianImpedanceControllerParams,
      PandaCartesianImpedanceControllerPose>;

  auto raw = ControllerFactory::create("panda_cartesian_impedance_controller");
  ASSERT_NE(raw, nullptr);
  auto* concrete = dynamic_cast<PandaCartesianImpedanceController*>(raw.get());
  ASSERT_NE(concrete, nullptr);

  const auto is_aligned = [](const void* ptr, std::size_t alignment) {
    return (reinterpret_cast<std::uintptr_t>(ptr) % alignment) == 0;
  };

  EXPECT_TRUE(is_aligned(concrete, alignof(PandaCartesianImpedanceController)));
  EXPECT_TRUE(is_aligned(
      static_cast<ComlessPandaCartesianImpedanceController*>(concrete),
      alignof(ComlessPandaCartesianImpedanceController)));
  EXPECT_TRUE(is_aligned(
      static_cast<CartesianRosInterface*>(concrete),
      alignof(CartesianRosInterface)));
  EXPECT_TRUE(is_aligned(
      static_cast<CartesianBase*>(concrete),
      alignof(CartesianBase)));
}

TEST(ControllerFactoryTest, RejectsUnknownControllerName) {
  EXPECT_THROW(
      ControllerFactory::create("nonexistent_controller"),
      std::invalid_argument);
}

}  // namespace
}  // namespace panda_controllers
