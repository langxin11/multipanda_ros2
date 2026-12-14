// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mujoco_ros/ros_two/plugin_utils.hpp>
#include <nav_msgs/msg/path.hpp>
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
  // In MuJoCo 3.2.0 and 4.1.0 classic rendering, the arrow mesh ends at half
  // of size[2]. Keep axis_length in metres, measured from origin to tip.
  if (type == mjGEOM_ARROW &&
      (mjVERSION_HEADER == 320 || mjVERSION_HEADER == 4001000))
    geom.size[2] *= 2;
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
    connector(scene, mjGEOM_ARROW, length * 0.014, origin, tip.data(),
              colors[i]);
  }
}

class Visualization final : public mujoco_ros::MujocoPlugin {
  using Path = nav_msgs::msg::Path;
  struct Trace {
    Color color;
    bool reported = false;
    double width;
    Path::ConstSharedPtr latest;
    rclcpp::Subscription<Path>::SharedPtr subscription;
  };
  std::shared_ptr<Trace> target_, actual_;
  int base_, flange_;

  std::shared_ptr<Trace> subscribe(const std::string& name, double width,
                                   std::array<double, 4> color) {
    if (!param(name + ".enabled", true)) return nullptr;
    auto trace = std::make_shared<Trace>();
    trace->width = param(name + ".width", width);
    if (!(trace->width > 0 && trace->width <= 0.1))
      throw std::invalid_argument(name + ".width");
    auto rgba = numbers(name + ".color", color);
    for (size_t i = 0; i < 4; ++i) {
      if (rgba[i] < 0 || rgba[i] > 1)
        throw std::invalid_argument(name + ".color");
      trace->color[i] = rgba[i];
    }
    // Share immutable snapshots with the viewer without holding a lock while
    // drawing.
    trace->subscription = get_node()->create_subscription<Path>(
        "/panda_circle_demo/paths/" + name, rclcpp::QoS(1).transient_local(),
        [weak = std::weak_ptr<Trace>(trace)](Path::ConstSharedPtr msg) {
          if (auto dest = weak.lock())
            std::atomic_store(&dest->latest, std::move(msg));
        });
    return trace;
  }

  void draw(const std::shared_ptr<Trace>& trace, mjData* data,
            mjvScene* scene) const {
    if (!trace) return;
    auto path = std::atomic_load(&trace->latest);
    if (!path || path->header.frame_id != "panda_link0" ||
        path->poses.size() < 2)
      return;
    const size_t last = path->poses.size() - 1;
    const size_t segments = std::min<size_t>(last, 160);
    // Leave gaps in the target so coincident feedback remains visible.
    const size_t dash = std::max<size_t>(1, segments / 24);
    const int initial_count = scene->ngeom;
    Point previous{};
    for (size_t i = 0; i <= segments && scene->ngeom < scene->maxgeom; ++i) {
      const auto& p = path->poses[i * last / segments].pose.position;
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        return;
      Point local{p.x, p.y, p.z}, world;
      mju_mulMatVec3(world.data(), data->xmat + 9 * base_, local.data());
      mju_addTo3(world.data(), data->xpos + 3 * base_);
      if (i && (trace != target_ || ((i - 1) / dash) % 2 == 0))
        connector(scene, mjGEOM_CYLINDER, trace->width / 2, previous.data(),
                  world.data(), trace->color);
      previous = world;
    }
    if (scene->ngeom > initial_count && !trace->reported) {
      trace->reported = true;
      RCLCPP_INFO(get_node()->get_logger(), "Drawing %s path in MuJoCo",
                  trace == target_ ? "target" : "actual");
    }
  }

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
      base_ = mj_name2id(model, mjOBJ_BODY, "panda_link0");
      if (base_ < 0) throw std::invalid_argument("missing panda_link0");
      target_ = subscribe("target", 0.006, {1, 0.35, 0, 1});
      actual_ = subscribe("actual", 0.004, {0, 0.9, 1, 1});
      flange_ = mj_name2id(model, mjOBJ_BODY, "panda_link8");
      if (flange_ < 0) throw std::invalid_argument("missing panda_link8");
      world_length_ = axisLength("world", 0.45);
      flange_length_ = axisLength("flange", 0.15);
      tcp_length_ = axisLength("tcp", 0.08);
      offset_ = numbers<3>("tcp.xyz", {0, 0, 0.1});
      auto rpy = numbers<3>("tcp.rpy", {0, 0, 0});
      // Fixed XYZ axes, equivalent to Rz(yaw) Ry(pitch) Rx(roll).
      mju_euler2Quat(orientation_, rpy.data(), "XYZ");
      RCLCPP_INFO(get_node()->get_logger(),
                  "MuJoCo axes (m): world=%g flange=%g tcp=%g", world_length_,
                  flange_length_, tcp_length_);
      return true;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Invalid visualization configuration: %s", error.what());
      return false;
    }
  }

  void Reset() override {
    for (auto& trace : {target_, actual_})
      if (trace) std::atomic_store(&trace->latest, Path::ConstSharedPtr{});
  }

  void RenderCallback(const mjModel*, mjData* data, mjvScene* scene) override {
    draw(target_, data, scene);
    draw(actual_, data, scene);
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
