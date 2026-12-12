#pragma once

#include <cmath>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <hardware_interface/loaned_state_interface.hpp>

namespace franka_example_controllers {

// Controllers request position/velocity pairs in joint order. Only publish a complete
// snapshot to the control law, even when one of the loaned interfaces is busy.
inline bool readJointStates(
    const std::vector<hardware_interface::LoanedStateInterface>& interfaces,
    Eigen::Matrix<double, 7, 1>& q, Eigen::Matrix<double, 7, 1>& dq,
    std::string_view arm_id = {}) {
  Eigen::Matrix<double, 7, 1> positions, velocities;
  Eigen::Index joint = 0;
  for (size_t i = 0; i + 1 < interfaces.size(); i += 2) {
    const auto& position = interfaces[i];
    const auto& velocity = interfaces[i + 1];
    const auto& name = position.get_prefix_name();
    if (!arm_id.empty() && (name.compare(0, arm_id.size(), arm_id) != 0 ||
                            name.compare(arm_id.size(), 6, "_joint") != 0)) {
      continue;
    }
    if (name != velocity.get_prefix_name() || position.get_interface_name() != "position" ||
        velocity.get_interface_name() != "velocity") {
      return false;
    }
    const auto p = position.get_optional();
    const auto v = velocity.get_optional();
    if (!p || !v || !std::isfinite(*p) || !std::isfinite(*v)) {
      return false;
    }
    positions[joint] = *p;
    velocities[joint] = *v;
    if (++joint == positions.size()) {
      q = positions;
      dq = velocities;
      return true;
    }
  }
  return false;
}

}  // namespace franka_example_controllers
