// SPDX-License-Identifier: Apache-2.0
#include <memory>
#include <vector>

#include <QApplication>
#include <rclcpp/logging.hpp>
#include <rclcpp/utilities.hpp>
#include <rviz_common/logging.hpp>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>
#include <rviz_common/visualization_frame.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/visualizer_app.hpp>

int main(int argc, char ** argv)
{
  auto args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> qt_args;
  for (auto & arg : args) {
    qt_args.push_back(arg.data());
  }
  int qt_argc = static_cast<int>(qt_args.size());
  qt_args.push_back(nullptr);
  if (qgetenv("XDG_SESSION_TYPE") == "wayland" && !qEnvironmentVariableIsSet("QT_QPA_PLATFORM")) {
    qputenv("QT_QPA_PLATFORM", "xcb");
  }
  QApplication app(qt_argc, qt_args.data());
  const auto logger = rclcpp::get_logger("panda_rviz");
  rviz_common::set_logging_handlers(
    [logger](const auto & msg, const auto &, size_t) {RCLCPP_DEBUG(logger, "%s", msg.c_str());},
    [logger](const auto & msg, const auto &, size_t) {RCLCPP_INFO(logger, "%s", msg.c_str());},
    [logger](const auto & msg, const auto &, size_t) {RCLCPP_WARN(logger, "%s", msg.c_str());},
    [logger](const auto & msg, const auto &, size_t) {RCLCPP_ERROR(logger, "%s", msg.c_str());});
  rviz_common::VisualizerApp rviz(
    std::make_unique<rviz_common::ros_integration::RosClientAbstraction>());
  rviz.setApp(&app);
  if (!rviz.init(argc, argv)) {
    return 1;
  }

  // Jazzy closes the window on SIGINT before the Qt event loop returns.
  // Cancel the render timer synchronously so a pending update cannot draw
  // another Ogre frame on a closed surface.
  for (auto * widget : QApplication::topLevelWidgets()) {
    if (auto * frame = qobject_cast<rviz_common::VisualizationFrame *>(widget)) {
      QObject::connect(
        &app, &QGuiApplication::lastWindowClosed,
        frame->getManager(), &rviz_common::VisualizationManager::stopUpdate);
    }
  }
  return app.exec();
}
