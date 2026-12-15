// Copyright 2025 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// \file
/// \brief Declaration of the SensorsNode class, a ROS 2 lifecycle node for sensor fusion tasks in
/// Easy Navigation.

#ifndef EASYNAV_SENSORS__SENSORSNODE_HPP_
#define EASYNAV_SENSORS__SENSORSNODE_HPP_

#include <mutex>
#include <unordered_map>
#include <vector>
#include <map>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "easynav_sensors/types/Perceptions.hpp"
#include "easynav_common/types/NavState.hpp"
#include "pluginlib/class_loader.hpp"

namespace easynav
{

/**
 * @class SensorsNode
 * @brief ROS 2 lifecycle node that manages sensor fusion in Easy Navigation.
 *
 * Collects, transforms, and publishes fused perception data from multiple sources.
 * Sensor handlers are loaded at runtime as pluginlib plugins, allowing users to add
 * new sensor types without modifying this node.
 *
 * Every RT cycle, a perception older than "forget_time" seconds (ROS time) is invalidated, so
 * nothing uses it until new data arrives. Sensors without data, or with old data, are reported
 * as "diagnostics.sensors" (WARN), on changes only.
 */
class SensorsNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(SensorsNode)
  using CallbackReturnT = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Constructor.
   * @param options Node configuration options.
   */
  explicit SensorsNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// @brief Destructor.
  ~SensorsNode();

  /**
   * @brief Configure the node.
   * @param state Lifecycle state.
   * @return SUCCESS if configuration succeeded.
   */
  CallbackReturnT on_configure(const rclcpp_lifecycle::State & state);

  /**
   * @brief Activate the node.
   * @param state Lifecycle state.
   * @return SUCCESS if activation succeeded.
   */
  CallbackReturnT on_activate(const rclcpp_lifecycle::State & state);

  /**
   * @brief Deactivate the node.
   * @param state Lifecycle state.
   * @return SUCCESS if deactivation succeeded.
   */
  CallbackReturnT on_deactivate(const rclcpp_lifecycle::State & state);

  /**
   * @brief Cleanup the node.
   * @param state Lifecycle state.
   * @return SUCCESS if cleanup succeeded.
   */
  CallbackReturnT on_cleanup(const rclcpp_lifecycle::State & state);

  /**
   * @brief Shutdown the node.
   * @param state Lifecycle state.
   * @return SUCCESS if shutdown succeeded.
   */
  CallbackReturnT on_shutdown(const rclcpp_lifecycle::State & state);

  /**
   * @brief Handle lifecycle transition errors.
   * @param state Lifecycle state.
   * @return SUCCESS if error was handled.
   */
  CallbackReturnT on_error(const rclcpp_lifecycle::State & state);

  /**
   * @brief Get the callback group for real-time tasks.
   * @return Shared pointer to the callback group.
   */
  rclcpp::CallbackGroup::SharedPtr get_real_time_cbg();

  /**
   * @brief Run one real-time sensor processing cycle.
   * @param trigger Force execution regardless of frequency.
   * @return True if cycle executed.
   */
  bool cycle_rt(std::shared_ptr<NavState> nav_state, bool trigger = false);

  /**
   * @brief Run one non-real-time processing cycle.
   */
  void cycle(std::shared_ptr<NavState> nav_state);

protected:
  /// @brief Sensor groups (set as group of keys in the NavState)
  std::map<std::string, std::vector<std::string>> groups_;

  /// @brief Pluginlib class loader for PerceptionHandler plugins.
  ///
  /// Declared before \ref handler_list_ so it is destroyed *after* it: members are
  /// destroyed in reverse declaration order, and each handler instance's vtable/code
  /// lives inside the shared library this loader dlopen()s. Destroying the loader
  /// (and therefore dlclose()-ing the library) before the instances would make their
  /// destructors call into unloaded code.
  std::unique_ptr<pluginlib::ClassLoader<PerceptionHandler>> handler_loader_;

  /// @brief vector of PerceptionHandler instances
  std::vector<std::shared_ptr<PerceptionHandler>> handler_list_;

  /**
   * @brief Guards \ref handler_list_ between the RT thread (cycle_rt) and
   * the non-RT thread (on_cleanup), which run concurrently.
   */
  std::mutex handler_list_mutex_;

private:
  /// @brief Drops the handlers and the sensor groups (cleanup, shutdown and error).
  void release_handlers();

  /// @brief Freshness of a sensor's data.
  enum class DataState : uint8_t {FRESH, NO_DATA, STALE};

  /// @brief Invalidates the perceptions older than "forget_time" and reports any change.
  void check_data_age(
    const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state);

  /// @brief Writes "diagnostics.sensors" from data_states_.
  void report_data_age(
    const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state);

  /// @brief Per handler (same order), the state last reported; sized on configure.
  std::vector<DataState> data_states_;
  bool data_age_reported_ {false};

  /// @brief Callback group for real-time operations.
  rclcpp::CallbackGroup::SharedPtr realtime_cbg_;

  /// @brief Publisher for the fused perception point cloud.
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr percept_pub_;

  /// @brief Last fused perception message.
  sensor_msgs::msg::PointCloud2 perecption_msg_;

  /// @brief Maximum age (seconds) of a perception to be used.
  double forget_time_ {1.0};

  /// @brief Target frame for perception fusion.
  std::string tf_prefix_;

  /// @brief A flag to initialize groups in the NavState just once
  bool groups_initialized = false;

  /// @brief Map from ROS message type string to the built-in default plugin name.
  /// Initialised once in the constructor with the five standard handlers.
  /// An explicit 'plugin:' parameter on any sensor only affects that sensor;
  /// it never modifies this table, so other sensors of the same type always
  /// fall back to the built-in default when 'plugin:' is omitted.
  std::unordered_map<std::string, std::string> type_to_plugin_;
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__SENSORSNODE_HPP_
