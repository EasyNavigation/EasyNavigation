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
/// \brief Implementation of the PlannerNode class.

#include <algorithm>
#include <iterator>
#include <cmath>

#include "pluginlib/class_loader.hpp"

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/msg/state.hpp"

#include "easynav_planner/PlannerNode.hpp"

namespace easynav
{

using namespace std::chrono_literals;

PlannerNode::PlannerNode(
  const rclcpp::NodeOptions & options)
: LifecycleNode("planner_node", options),
  planner_(*this, "easynav_core", "easynav::PlannerMethodBase", "planner_types")
{
}

PlannerNode::~PlannerNode()
{
  if (get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVE_SHUTDOWN);
  }
  if (get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_INACTIVE_SHUTDOWN);
  }
  if (get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_UNCONFIGURED_SHUTDOWN);
  }

  planner_.release();
}

using CallbackReturnT = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

CallbackReturnT
PlannerNode::on_configure([[maybe_unused]] const rclcpp_lifecycle::State & state)
{
<<<<<<< HEAD
  std::vector<std::string> planner_types;
  declare_parameter("planner_types", planner_types);
  get_parameter("planner_types", planner_types);

  if (planner_types.size() > 1) {
    RCLCPP_ERROR(
      get_logger(),
      "You must instance one planner.  [%lu] found", planner_types.size());
    return CallbackReturnT::FAILURE;
  }

  for (const auto & planner_type : planner_types) {
    std::string plugin;
    declare_parameter(planner_type + std::string(".plugin"), plugin);
    get_parameter(planner_type + std::string(".plugin"), plugin);

    try {
      RCLCPP_INFO(
        get_logger(),
        "Loading PlannerMethodBase %s [%s]", planner_type.c_str(), plugin.c_str());

      planner_method_ = planner_loader_->createSharedInstance(plugin);

      try {
        planner_method_->initialize(shared_from_this(), planner_type);
      } catch (const std::runtime_error & e) {
        RCLCPP_ERROR(
          get_logger(),
          "Unable to initialize [%s]. Error: %s", plugin.c_str(), e.what());
        return CallbackReturnT::FAILURE;
      }

      RCLCPP_INFO(
        get_logger(),
        "Loaded PlannerMethodBase %s [%s]", planner_type.c_str(), plugin.c_str());
    } catch (pluginlib::PluginlibException & ex) {
      RCLCPP_ERROR(
        get_logger(),
        "Unable to load plugin %s. Error: %s", plugin.c_str(), ex.what());
      return CallbackReturnT::FAILURE;
    }
  }

  return CallbackReturnT::SUCCESS;
=======
  return planner_.configure() ? CallbackReturnT::SUCCESS : CallbackReturnT::FAILURE;
>>>>>>> rolling
}

CallbackReturnT
PlannerNode::on_activate([[maybe_unused]] const rclcpp_lifecycle::State & state)
{
  // The time inactive is not slowness
  for (const auto & planner : planner_.get_all()) {
    planner->reset_rate_monitors();
  }
  return CallbackReturnT::SUCCESS;
}

CallbackReturnT
PlannerNode::on_deactivate([[maybe_unused]] const rclcpp_lifecycle::State & state)
{
  return CallbackReturnT::SUCCESS;
}

CallbackReturnT
PlannerNode::on_cleanup([[maybe_unused]] const rclcpp_lifecycle::State & state)
{
  planner_.release();
  return CallbackReturnT::SUCCESS;
}

CallbackReturnT
PlannerNode::on_shutdown([[maybe_unused]] const rclcpp_lifecycle::State & state)
{
  planner_.release();
  return CallbackReturnT::SUCCESS;
}

CallbackReturnT
PlannerNode::on_error([[maybe_unused]] const rclcpp_lifecycle::State & state)
{
  planner_.release();
  return CallbackReturnT::SUCCESS;
}

void
PlannerNode::cycle(std::shared_ptr<NavState> nav_state, bool trigger)
{
  auto planner_method = planner_.get();
  if (planner_method == nullptr) {return;}

  if (trigger) {
    planner_method->force_update(*nav_state);
  } else {
    planner_method->internal_update(*nav_state);
  }
  check_path(*nav_state);
}

void
PlannerNode::check_path(NavState & nav_state)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  if (!nav_state.has("path")) {return;}

  auto path = nav_state.get_safe<nav_msgs::msg::Path>("path");
  const bool finite = std::all_of(
    path.poses.begin(), path.poses.end(), [](const geometry_msgs::msg::PoseStamped & p) {
      const auto & q = p.pose;
      const double values[] = {q.position.x, q.position.y, q.position.z, q.orientation.x,
        q.orientation.y, q.orientation.z, q.orientation.w};
      const auto is_finite = [](double v) {return std::isfinite(v);};
      return std::all_of(std::begin(values), std::end(values), is_finite);
    });
  if (!finite) {
    path.poses.clear();  // Nothing to follow: controllers stop.
    nav_state.set("path", path);
  }

  // Nothing to report until something goes wrong; then, only changes.
  if (last_path_finite_ ? *last_path_finite_ == finite : finite) {return;}
  last_path_finite_ = finite;

  DiagnosticStatus status;
  status.name = "path";
  status.hardware_id = "planner";
  if (finite) {
    status.level = DiagnosticStatus::OK;
    status.message = "Path finite";
  } else {
    status.level = DiagnosticStatus::ERROR;
    status.message = "The planner produced a non-finite path: discarded";
    RCLCPP_ERROR(get_logger(), "%s", status.message.c_str());
  }
  nav_state.set("diagnostics.path", status);
  nav_state.add_to_group("diagnostics", "diagnostics.path");
}

const rclcpp::Time
PlannerNode::get_last_rt_execution_ts() const
{
  auto planner_method = planner_.get();
  if (planner_method == nullptr) {return rclcpp::Time();}

  return planner_method->get_last_rt_execution_ts();
}

const rclcpp::Time
PlannerNode::get_last_execution_ts() const
{
  auto planner_method = planner_.get();
  if (planner_method == nullptr) {return rclcpp::Time();}

  return planner_method->get_last_execution_ts();
}

}  // namespace easynav
