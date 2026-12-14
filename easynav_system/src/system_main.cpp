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

#include <semaphore.h>

#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <atomic>
#include <thread>
#include <chrono>
#include <future>

#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/msg/state.hpp"

#include "easynav_system/RealTime.hpp"
#include "easynav_system/SystemNode.hpp"
#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_common/TransformListener.hpp"
#include "easynav_common/YTSession.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/transform_listener.hpp"

using namespace std::chrono_literals;

namespace
{
std::atomic_bool g_stop{false};
std::atomic<int64_t> g_last_signal_ns{0};
std::atomic<int> g_signals{0};
std::atomic_bool g_watcher_done{false};
sem_t g_signal_sem;

// 1st signal: stop the loops. 2nd: shut rclcpp down (unblocks a wait for the clock while
// configuring) from signal_watcher(). 3rd: last resort, exit without closing DDS.
void handle_shutdown_signal([[maybe_unused]] int signum)
{
  constexpr int64_t kDebounceNs = 1'000'000'000;  // 1s
  const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  const int64_t last_ns = g_last_signal_ns.load(std::memory_order_relaxed);
  if (last_ns != 0 && now_ns - last_ns <= kDebounceNs) {return;}
  g_last_signal_ns.store(now_ns, std::memory_order_relaxed);

  const int n = g_signals.fetch_add(1, std::memory_order_relaxed) + 1;
  g_stop.store(true, std::memory_order_relaxed);
  if (n == 2) {
    sem_post(&g_signal_sem);  // async-signal-safe
  } else if (n >= 3) {
    std::_Exit(1);
  }
}

// rclcpp::shutdown() is not async-signal-safe: a thread does it, as rclcpp's own handler.
void signal_watcher()
{
  while (sem_wait(&g_signal_sem) != 0) {}  // EINTR
  if (!g_watcher_done.load() && rclcpp::ok()) {
    RCLCPP_WARN(rclcpp::get_logger("easynav_system"), "Second signal: shutting rclcpp down");
    rclcpp::shutdown();
  }
}

/// @brief Runs signal_watcher() and stops it on destruction.
struct SignalWatcher
{
  SignalWatcher()
  {
    sem_init(&g_signal_sem, 0, 0);
    thread = std::thread(signal_watcher);
  }
  ~SignalWatcher()
  {
    g_watcher_done.store(true);
    sem_post(&g_signal_sem);
    thread.join();
    sem_destroy(&g_signal_sem);
  }
  std::thread thread;
};

/// @brief Shuts rclcpp down on destruction. Declared before the nodes, it runs after they are
/// destroyed on any return, so their shutdown transitions still have a valid context.
struct RclcppShutdownGuard
{
  ~RclcppShutdownGuard()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  RclcppShutdownGuard rclcpp_shutdown_guard;
  SignalWatcher signal_watcher_guard;
  std::signal(SIGINT, handle_shutdown_signal);
  std::signal(SIGTERM, handle_shutdown_signal);

  std::thread rt_thread;
  std::optional<std::string> shutdown_reason;
  {
    // Executors live in this scope and will be destroyed after join().
    rclcpp::executors::SingleThreadedExecutor exe_nort;
    rclcpp::executors::SingleThreadedExecutor exe_rt;

    auto system_node = easynav::SystemNode::make_shared();

#ifdef EASYNAV_DEBUG_WITH_YAETS
    // Must run before any EASYNAV_TRACE_EVENT/EASYNAV_TRACE_NAMED_EVENT in
    // this process (the first such call constructs the YTSession singleton
    // and its namespace can't be changed afterwards): picks this instance's
    // trace log ("/tmp/easynav_<ns>.log", or "/tmp/easynav.log" if
    // unnamespaced) so multiple EasyNav instances don't collide and the
    // TUI/CLI tools can find the right one by namespace instead of PID.
    easynav::YTSession::getInstance(std::string(system_node->get_namespace()));
#endif

    exe_nort.add_node(system_node->get_node_base_interface());
    exe_rt.add_callback_group(
      system_node->get_real_time_cbg(),
      system_node->get_node_base_interface());

    auto tf_node = rclcpp::Node::make_shared("tf_node");

    auto tf_clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    auto tf_buffer = easynav::RTTFBuffer::getInstance(tf_clock);

    for (auto & node : system_node->get_system_nodes()) {
      exe_nort.add_node(node.second.node_ptr->get_node_base_interface());
      if (node.second.realtime_cbg != nullptr) {
        exe_rt.add_callback_group(
          node.second.realtime_cbg,
          node.second.node_ptr->get_node_base_interface());
      }
    }

    // Lifecycle: configure -> activate
    system_node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
    if (g_stop.load(std::memory_order_relaxed)) {
      RCLCPP_INFO(system_node->get_logger(), "Stopped while configuring");
      return 0;
    }
    if (system_node->get_current_state().id() !=
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    {
      RCLCPP_ERROR(system_node->get_logger(), "Unable to configure EasyNav");
      return 1;
    }

    const bool safety_mode = system_node->get_safety().is_safety_mode();
    if (system_node->get_safety().is_memory_lock_requested()) {
      // Before activating: the robot never moves if this fails.
      const auto error = easynav::lock_memory();
      if (!error.empty()) {
        RCLCPP_FATAL(
          system_node->get_logger(), "[safety.lock_memory] Unable to lock memory: %s",
          error.c_str());
        return 1;
      }
      RCLCPP_INFO(system_node->get_logger(), "[safety.lock_memory] Memory locked");
    }

    system_node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
    if (system_node->get_current_state().id() !=
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
      RCLCPP_ERROR(system_node->get_logger(), "Unable to activate EasyNav");
      return 1;
    }

    // Declared and validated by SystemNode.
    const bool use_real_time = system_node->get_parameter("use_real_time").as_bool();
    const double rt_freq = system_node->get_parameter("rt_freq").as_double();
    const double freq = system_node->get_parameter("freq").as_double();
    const double spin_time_rt = system_node->get_parameter("spin_time_rt").as_double();
    const double spin_time_nort = system_node->get_parameter("spin_time_nort").as_double();

    // Convert spin timeouts from seconds to nanoseconds and cast to chrono type
    const auto spin_duration_rt = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(spin_time_rt)
    );

    const auto spin_duration_nort = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(spin_time_nort)
    );

<<<<<<< HEAD
    // Cooperative shutdown on SIGINT
    rclcpp::on_shutdown(
      [&]() {
        stop.store(true, std::memory_order_relaxed);
        exe_rt.cancel();
        exe_nort.cancel();
      });

=======
>>>>>>> rolling
    // RT thread
    std::promise<std::string> rt_setup;
    auto rt_setup_result = rt_setup.get_future();
    rt_thread = std::thread(
      [&, tf_node, tf_buffer, system_node, use_real_time, safety_mode]() {
        std::string error;
        if (use_real_time) {
          RCLCPP_INFO(system_node->get_logger(), "Selected Real-Time");
<<<<<<< HEAD
          sched_param sch; sch.sched_priority = 80;
          if (sched_setscheduler(0, SCHED_FIFO, &sch) == -1) {
            RCLCPP_WARN(
              system_node->get_logger(),
              "Failed to set Real Time. Running with normal priority.");
          }
=======
          error = easynav::set_real_time_priority(easynav::kRealTimePriority);
>>>>>>> rolling
        } else {
          RCLCPP_INFO(system_node->get_logger(), "Selected NO Real-Time");
        }
        rt_setup.set_value(error);
        if (!error.empty()) {
          if (safety_mode) {
            return;  // No RT cycle: main() terminates EasyNav.
          }
          RCLCPP_WARN(
            system_node->get_logger(), "Failed to set Real Time (%s). Running with normal "
            "priority.", error.c_str());
        }

<<<<<<< HEAD
        tf2_ros::TransformListener tf_listener(*tf_buffer, tf_node, true);
=======
        auto tf_listener = easynav::make_transform_listener(*tf_buffer, tf_node, true);
>>>>>>> rolling

        rclcpp::WallRate rate(rt_freq);
        while (!g_stop.load(std::memory_order_relaxed)) {
          if (system_node->get_current_state().id() ==
          lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
          {
            EASYNAV_TRACE_NAMED_EVENT("easynav_system::spin_rt=cycle");
            system_node->system_cycle_rt();
          }
          {
            EASYNAV_TRACE_NAMED_EVENT("easynav_system::spin_rt=callbacks");
            exe_rt.spin_all(spin_duration_rt);
          }
          rate.sleep();
        }
      });

    const auto rt_error = rt_setup_result.get();
    if (!rt_error.empty() && safety_mode) {
      system_node->request_shutdown("[safety.mode] no real-time scheduling: " + rt_error);
    }

    // Non-RT loop
    rclcpp::WallRate rate(freq);
    while (!g_stop.load(std::memory_order_relaxed) && !system_node->is_shutdown_requested()) {
      if (system_node->get_current_state().id() ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        EASYNAV_TRACE_NAMED_EVENT("easynav_system::spin_nort=cycle");
        system_node->system_cycle();
      }
      // Between cycles: a reconfiguration requested by the recovery system.
      system_node->apply_pending_reconfigure();
      {
        EASYNAV_TRACE_NAMED_EVENT("easynav_system::spin_nort=callbacks");
        exe_nort.spin_all(spin_duration_nort);
      }
      rate.sleep();
    }

    // Ensure stop flag visible and cancel executors (idempotent)
    g_stop.store(true, std::memory_order_relaxed);
    exe_rt.cancel();
    exe_nort.cancel();

    if (rt_thread.joinable()) {
      rt_thread.join();
    }

    // An unrecoverable error while Active (found by a recovery mitigation, or no real time in
    // safety.mode). As its supervisor, deactivate EasyNav: SystemNode turns that into the
    // lifecycle's error path (Deactivating -> ErrorProcessing -> Finalized). Both loops are
    // stopped, so no cycle runs concurrently with the transition.
    if (system_node->is_shutdown_requested()) {
      shutdown_reason = system_node->get_shutdown_reason();
      system_node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE);
      if (system_node->get_current_state().id() !=
        lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED)
      {
        RCLCPP_ERROR(
          system_node->get_logger(), "EasyNav did not reach Finalized (state: %s)",
          system_node->get_current_state().label().c_str());
      }
    }
  }

#ifdef EASYNAV_DEBUG_WITH_YAETS
  // Singletons are not destroyed at exit: flush the trace log now that nothing traces
  easynav::YTSession::removeInstance();
#endif

  rclcpp::shutdown();

  if (shutdown_reason.has_value()) {
    // Last thing on the terminal, after every other node's shutdown logs.
    std::fprintf(
      stderr,
      "\n========================== EasyNav terminated ===========================\n"
      "%s\n"
      "=========================================================================\n",
      shutdown_reason->c_str());
    return 1;
  }
  return 0;
}
