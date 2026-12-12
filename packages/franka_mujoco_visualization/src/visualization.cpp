// SPDX-License-Identifier: Apache-2.0
#include <array>
#include <cmath>
#include <mujoco_ros/ros_two/plugin_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <stdexcept>
#include <vector>

namespace franka_mujoco_visualization {
using Point = std::array<mjtNum, 3>;
using Color = std::array<float, 4>;

void connector(mjvScene* scene, int type, double width, const mjtNum* start,
               const mjtNum* end, const Color& color) {
  if (scene->ngeom >= scene->maxgeom || mju_dist3(start, end) < 1e-8) return;
  auto& geom = scene->geoms[scene->ngeom++];
  mjv_initGeom(&geom, type, nullptr, nullptr, nullptr, color.data());
  mjv_connector(&geom, type, width, start, end);
  geom.category = mjCAT_DECOR;
}

void axes(mjvScene* scene, const mjtNum* origin, const mjtNum* rotation,
          double length) {
  if (!length) return;
  constexpr Color colors[] = {{1, 0, 0, 1}, {0, 1, 0, 1}, {0, 0.35f, 1, 1}};
  for (int i = 0; i < 3; ++i) {
    Point tip;
    for (int j = 0; j < 3; ++j)
      tip[j] = origin[j] + length * rotation[3 * j + i];
    connector(scene, mjGEOM_ARROW, length * 0.025, origin, tip.data(),
              colors[i]);
  }
}

class Visualization final : public mujoco_ros::MujocoPlugin {
  int flange_;
  double world_length_, flange_length_, tcp_length_;
  Point offset_;
  mjtNum orientation_[4];

  template <typename T>
  T param(const std::string& key, T fallback) {
    auto node = get_node();
    if (!node->has_parameter(key)) node->declare_parameter<T>(key, fallback);
    return node->get_parameter(key).get_value<T>();
  }

  double axisLength(const std::string& name, double fallback) {
    double length = param(name + ".axis_length", fallback);
    if (!(length > 0 && length <= 2))
      throw std::invalid_argument(name + ".axis_length");
    return param(name + ".enabled", name != "tcp") ? length : 0;
  }

  template <size_t N>
  std::array<double, N> numbers(const std::string& name,
                                std::array<double, N> fallback) {
    auto values =
        param(name, std::vector<double>(fallback.begin(), fallback.end()));
    if (values.size() != N) throw std::invalid_argument(name);
    for (size_t i = 0; i < N; ++i) {
      if (!std::isfinite(values[i])) throw std::invalid_argument(name);
      fallback[i] = values[i];
    }
    return fallback;
  }

  bool Load(const mjModel* model, mjData*) override {
    try {
      flange_ = mj_name2id(model, mjOBJ_BODY, "panda_link8");
      if (flange_ < 0) throw std::invalid_argument("missing panda_link8");
      world_length_ = axisLength("world", 0.15);
      flange_length_ = axisLength("flange", 0.08);
      tcp_length_ = axisLength("tcp", 0.06);
      offset_ = numbers<3>("tcp.xyz", {0, 0, 0.1});
      auto rpy = numbers<3>("tcp.rpy", {0, 0, 0});
      // Fixed XYZ axes, equivalent to Rz(yaw) Ry(pitch) Rx(roll).
      mju_euler2Quat(orientation_, rpy.data(), "XYZ");
      return true;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Invalid visualization configuration: %s", error.what());
      return false;
    }
  }

  void Reset() override {}

  void RenderCallback(const mjModel*, mjData* data, mjvScene* scene) override {
    axes(scene, data->xpos, data->xmat, world_length_);
    const auto* origin = data->xpos + 3 * flange_;
    axes(scene, origin, data->xmat + 9 * flange_, flange_length_);
    if (tcp_length_) {
      mjtNum pos[3], quat[4], mat[9];
      mju_mulPose(pos, quat, origin, data->xquat + 4 * flange_, offset_.data(),
                  orientation_);
      mju_quat2Mat(mat, quat);
      axes(scene, pos, mat, tcp_length_);
    }
  }
};
}  // namespace franka_mujoco_visualization

PLUGINLIB_EXPORT_CLASS(franka_mujoco_visualization::Visualization,
                       mujoco_ros::MujocoPlugin)
