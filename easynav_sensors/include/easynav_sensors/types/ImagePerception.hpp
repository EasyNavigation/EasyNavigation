// Copyright 2025 Intelligent Robotics Lab
//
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
/// \brief Defines data structures and utilities for representing and processing image perceptions.
///
/// This file contains the definition of the ImagePerception class, which holds image sensor data
/// (as cv::Mat), and the ImagePerceptionHandler class, which handles subscriptions to image
/// messages and transforms them into ImagePerception instances. It also defines an alias for a
/// collection of such perceptions.

#ifndef EASYNAV_SENSORS__TYPES__IMAGEPERCEPTION_HPP_
#define EASYNAV_SENSORS__TYPES__IMAGEPERCEPTION_HPP_

#include <mutex>
#include <string>
#include <utility>
#include <vector>
#include <memory>

<<<<<<< HEAD
#include "cv_bridge/cv_bridge.h"
=======
#if __has_include("cv_bridge/cv_bridge.hpp")
#include "cv_bridge/cv_bridge.hpp"
#else
#include "cv_bridge/cv_bridge.h"  // Humble: no .hpp header yet
#endif
>>>>>>> rolling

#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "easynav_sensors/types/Perceptions.hpp"

namespace easynav
{

/// \class ImagePerception
/// \brief Represents a single image perception from a sensor.
///
/// Inherits from PerceptionBase and stores an OpenCV image (cv::Mat) along with metadata such as
/// timestamp and frame_id.
class ImagePerception : public PerceptionBase
{
public:
  /// \brief Group identifier for image perceptions.
  static constexpr std::string_view default_group_ = "image";

  /// \brief Returns whether the given ROS 2 type name is supported by this perception.
  /// \param t Fully qualified message type name (e.g., "sensor_msgs/msg/Image").
  /// \return true if \p t equals "sensor_msgs/msg/Image", otherwise false.
  static inline bool supports_msg_type(std::string_view t)
  {
    return t == "sensor_msgs/msg/Image";
  }

  ImagePerception()
  {
    [[maybe_unused]] static const bool _ = [] {
        ::easynav::NavState::register_printer<ImagePerception>(
          [](const ImagePerception & perception) {
            std::ostringstream ret;
            ret << "{ " << perception.stamp.seconds()
                << " } ImagePerception ("
                << perception.data.cols << " x " << perception.data.rows
                << ") in frame [" << perception.frame_id
                << "] with ts " << perception.stamp.seconds() << "\n";
            return ret.str();
          });
        return true;
      }();
  }

  ImagePerception(const ImagePerception & other)
  {
    std::lock_guard<std::mutex> lock(other.mutex_);
    stamp = other.stamp;
    frame_id = other.frame_id;
    valid = other.valid;
    new_data = other.new_data;
    data = other.data;
  }

  ImagePerception & operator=(const ImagePerception & other)
  {
    if (this == &other) {
      return *this;
    }

    std::scoped_lock lock(mutex_, other.mutex_);
    stamp = other.stamp;
    frame_id = other.frame_id;
    valid = other.valid;
    new_data = other.new_data;
    data = other.data;

    return *this;
  }

  /// \brief Image data received from the sensor.
  ///
  /// The matrix layout follows OpenCV conventions. The encoding and channel depth depend on
  /// upstream conversion (typically via cv_bridge).
  cv::Mat data;

  /// \brief Atomically overwrites stamp/frame_id/data with a successfully decoded image and
  /// marks the perception valid.
  ///
  /// Guards against a concurrent copy (e.g. via \c NavState::get_safe()) observing a
  /// partially-updated object while this handler's RT-thread callback is writing.
  void set_data(
    cv::Mat && image, const rclcpp::Time & msg_stamp,
    const std::string & msg_frame_id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stamp = msg_stamp;
    frame_id = msg_frame_id;
    new_data = true;
    data = std::move(image);
    valid = true;
  }

  /// \brief Atomically records a failed decode: updates stamp/frame_id, marks invalid, and
  /// leaves \ref data untouched (matches the pre-existing behavior on cv_bridge exceptions).
  void mark_invalid(const rclcpp::Time & msg_stamp, const std::string & msg_frame_id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stamp = msg_stamp;
    frame_id = msg_frame_id;
    new_data = true;
    valid = false;
  }

  /// \brief Atomically reads and clears \ref new_data.
  /// \return The value of \ref new_data before it was cleared.
  bool consume_new_data()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool had_new_data = new_data;
    new_data = false;
    return had_new_data;
  }

protected:
  mutable std::mutex mutex_;
};

/// \class ImagePerceptionHandler
/// \brief Handles the creation and updating of ImagePerception instances from
/// sensor_msgs::msg::Image messages.
///
/// This class provides methods to register subscriptions to image topics, decode incoming messages
/// into cv::Mat using cv_bridge, and update target ImagePerception instances.
class ImagePerceptionHandler : public PerceptionHandler
{
public:
  /// \brief Optional post-initialization hook for subclasses.
  /// Here, the handler must reserve memory to store the perception data
  /// and create any Subscription or similar objects to read the data.
  void on_initialize() override;

  /// @brief Run one real-time sensor processing cycle.
  /// This method is called by the SensorsNode before executing its cycle_rt.
  /// Here the handler should update the NavState with the sensor data.
  /// If new data arrived before this call and the state is updated, it must return true.
  ///
  /// @param nav_state Pointer to the NavState to store the sensor data.
  /// @return True if new data was stored (to trigger processing).
  bool cycle_rt([[maybe_unused]] std::shared_ptr<NavState> nav_state) override;

  /// \brief The perception this handler keeps up to date.
  std::shared_ptr<PerceptionBase> get_perception() const override {return perception_data_;}

private:
  /// \brief pointer to the perception data
  std::shared_ptr<ImagePerception> perception_data_ {nullptr};

  /// \brief pointer to the subscription object
  rclcpp::SubscriptionBase::SharedPtr perception_sub_;
};

/**
 * @typedef ImagePerceptions
 * @brief Alias for a vector of shared pointers to ImagePerception objects.
 *
 * The container can represent a time-ordered or batched collection, depending on producer logic.
 */
using ImagePerceptions =
  std::vector<std::shared_ptr<ImagePerception>>;

/// \brief Retrieves the latest timestamp among a set of image-based perceptions.
/// \param perceptions Container of image-based perceptions.
/// \return The most recent timestamp found in \p perceptions, or a default-constructed
/// \c rclcpp::Time if \p perceptions is empty.
rclcpp::Time get_latest_image_perceptions_stamp(const ImagePerceptions & perceptions);

}  // namespace easynav

#endif  // EASYNAV_SENSORS__TYPES__IMAGEPERCEPTION_HPP_
