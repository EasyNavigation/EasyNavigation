// Copyright 2026 Intelligent Robotics Lab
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
/// \brief PointPerception sets new_data only when the visible perception changes: reads
/// (integrate_pending_perceptions(), fuse()) must not re-trigger the RT cycle (#162).

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using namespace std::chrono_literals;

namespace
{

rclcpp::Time t(int sec) {return rclcpp::Time(sec, 0, RCL_ROS_TIME);}

pcl::PointCloud<pcl::PointXYZ> cloud(std::size_t n)
{
  pcl::PointCloud<pcl::PointXYZ> c;
  c.points.resize(n, pcl::PointXYZ(1.0f, 0.0f, 0.0f));
  c.width = static_cast<uint32_t>(n);
  c.height = 1;
  return c;
}

// What the subscription callback does with each message.
void receive(easynav::PointPerception & p, const std::string & frame, int sec, std::size_t n = 3)
{
  p.set_pending_cloud(cloud(n), std::string(frame), t(sec));
  p.integrate_pending_perceptions();
}

}  // namespace

class PointPerceptionTriggerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
    clock_node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("trigger_test_clock");
    tf_ = easynav::RTTFBuffer::getInstance(clock_node_->get_clock());
    set_tf("laser_static", t(0), true);  // valid at any stamp
  }

  static void TearDownTestSuite()
  {
    clock_node_.reset();
    rclcpp::shutdown();
  }

  // base_link -> \p frame at \p stamp.
  static void set_tf(const std::string & frame, const rclcpp::Time & stamp, bool is_static)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = "base_link";
    tf.child_frame_id = frame;
    tf.transform.rotation.w = 1.0;
    tf_->setTransform(tf, "test", is_static);
  }

  static inline rclcpp_lifecycle::LifecycleNode::SharedPtr clock_node_;
  static inline easynav::RTTFBuffer * tf_ {nullptr};
};

TEST_F(PointPerceptionTriggerTest, EmptyPerceptionNeverTriggers)
{
  easynav::PointPerception p;
  for (int i = 0; i < 3; ++i) {
    p.integrate_pending_perceptions();
    EXPECT_FALSE(p.consume_new_data());
  }
  EXPECT_FALSE(p.valid);
  EXPECT_TRUE(p.data.empty());
}

TEST_F(PointPerceptionTriggerTest, NewMessageTriggersOnceAndReadsDoNotRearm)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1, 5);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_FALSE(p.consume_new_data()) << "consume clears it";

  for (int i = 0; i < 50; ++i) {
    p.integrate_pending_perceptions();
    ASSERT_FALSE(p.consume_new_data()) << "read #" << i << " re-armed new_data";
  }
  EXPECT_TRUE(p.valid);
  EXPECT_EQ(p.stamp.nanoseconds(), t(1).nanoseconds());
  EXPECT_EQ(p.frame_id, "laser_static");
  EXPECT_EQ(p.data.size(), 5u);
}

TEST_F(PointPerceptionTriggerTest, NewDataStaysSetUntilConsumed)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  p.integrate_pending_perceptions();
  p.integrate_pending_perceptions();
  EXPECT_TRUE(p.consume_new_data()) << "reads must not clear an unconsumed message";
  EXPECT_FALSE(p.consume_new_data());
}

TEST_F(PointPerceptionTriggerTest, EachMessageTriggersOnceWithReadsInBetween)
{
  easynav::PointPerception p;
  for (int sec = 1; sec <= 10; ++sec) {
    receive(p, "laser_static", sec, static_cast<std::size_t>(sec));
    int triggers = 0;
    for (int cycle = 0; cycle < 5; ++cycle) {  // RT cycles: read, then consume
      p.integrate_pending_perceptions();
      triggers += p.consume_new_data() ? 1 : 0;
    }
    EXPECT_EQ(triggers, 1) << "message at " << sec << " s";
    EXPECT_EQ(p.stamp.nanoseconds(), t(sec).nanoseconds());
    EXPECT_EQ(p.data.size(), static_cast<std::size_t>(sec));
  }
}

TEST_F(PointPerceptionTriggerTest, MessagesBetweenCyclesTriggerOnce)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  receive(p, "laser_static", 2);
  receive(p, "laser_static", 3);
  EXPECT_TRUE(p.consume_new_data());
  p.integrate_pending_perceptions();
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.stamp.nanoseconds(), t(3).nanoseconds());
}

TEST_F(PointPerceptionTriggerTest, PendingMessageIntegratedByReadTriggers)
{
  // The message is only stored; the first read integrates it.
  easynav::PointPerception p;
  p.set_pending_cloud(cloud(4), "laser_static", t(1));
  EXPECT_FALSE(p.consume_new_data());
  p.integrate_pending_perceptions();
  EXPECT_TRUE(p.consume_new_data());
  p.integrate_pending_perceptions();
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.data.size(), 4u);
}

TEST_F(PointPerceptionTriggerTest, LateTfTriggersWhenTheNewerScanBecomesVisible)
{
  set_tf("laser_late", t(10), false);
  easynav::PointPerception p;
  receive(p, "laser_late", 10, 2);
  EXPECT_TRUE(p.consume_new_data());

  // Newer scan without TF yet: the visible one does not change, so no trigger.
  receive(p, "laser_late", 11, 7);
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.stamp.nanoseconds(), t(10).nanoseconds());
  EXPECT_EQ(p.data.size(), 2u);
  p.integrate_pending_perceptions();
  EXPECT_FALSE(p.consume_new_data());

  // Its TF arrives: the next read shows it and triggers once.
  set_tf("laser_late", t(11), false);
  p.integrate_pending_perceptions();
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.stamp.nanoseconds(), t(11).nanoseconds());
  EXPECT_EQ(p.data.size(), 7u);
  p.integrate_pending_perceptions();
  EXPECT_FALSE(p.consume_new_data());
}

TEST_F(PointPerceptionTriggerTest, WithoutTfEachNewerScanTriggers)
{
  easynav::PointPerception p;
  receive(p, "laser_no_tf", 1);
  EXPECT_TRUE(p.consume_new_data());
  p.integrate_pending_perceptions();
  EXPECT_FALSE(p.consume_new_data());

  receive(p, "laser_no_tf", 2);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.stamp.nanoseconds(), t(2).nanoseconds());
  for (int i = 0; i < 5; ++i) {
    p.integrate_pending_perceptions();
    EXPECT_FALSE(p.consume_new_data());
  }
}

TEST_F(PointPerceptionTriggerTest, OlderOutOfOrderScanDoesNotTrigger)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 5, 5);
  EXPECT_TRUE(p.consume_new_data());

  receive(p, "laser_static", 3, 3);
  EXPECT_FALSE(p.consume_new_data());
  EXPECT_EQ(p.stamp.nanoseconds(), t(5).nanoseconds());
  EXPECT_EQ(p.data.size(), 5u);
}

TEST_F(PointPerceptionTriggerTest, StaleDataIsNotRevivedByReads)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  EXPECT_TRUE(p.consume_new_data());

  p.valid = false;  // what SensorsNode does when the data expires
  for (int i = 0; i < 5; ++i) {
    p.integrate_pending_perceptions();
    EXPECT_FALSE(p.consume_new_data());
    EXPECT_FALSE(p.valid);
  }

  receive(p, "laser_static", 2);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_TRUE(p.valid);
}

TEST_F(PointPerceptionTriggerTest, ScanFromAnotherFrameWithSameStampTriggers)
{
  easynav::PointPerception p;
  receive(p, "laser_no_tf_a", 1);
  EXPECT_TRUE(p.consume_new_data());
  receive(p, "laser_no_tf_b", 1);
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.frame_id, "laser_no_tf_b");
}

TEST_F(PointPerceptionTriggerTest, ResentScanWithSameStampTriggers)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1, 2);
  EXPECT_TRUE(p.consume_new_data());
  receive(p, "laser_static", 1, 6);  // e.g. a coarse sim clock
  EXPECT_TRUE(p.consume_new_data());
  EXPECT_EQ(p.data.size(), 6u);
  p.integrate_pending_perceptions();
  EXPECT_FALSE(p.consume_new_data());
}

TEST_F(PointPerceptionTriggerTest, RepeatedFuseDoesNotRearm)
{
  auto p = std::make_shared<easynav::PointPerception>();
  receive(*p, "laser_static", 1);
  EXPECT_TRUE(p->consume_new_data());

  easynav::PointPerceptions perceptions{p};
  for (int i = 0; i < 20; ++i) {
    easynav::PointPerceptionsOpsView view(perceptions);
    view.fuse("base_link");
    ASSERT_FALSE(p->consume_new_data()) << "fuse #" << i << " re-armed new_data";
  }

  receive(*p, "laser_static", 2);
  easynav::PointPerceptionsOpsView view(perceptions);
  view.fuse("base_link");
  EXPECT_TRUE(p->consume_new_data());
}

// The issue's scenario end to end: handler cycle_rt() and plugins calling fuse() each cycle.
TEST_F(PointPerceptionTriggerTest, HandlerTriggersOncePerScanWhilePluginsFuse)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("trigger_test_handler");
  auto cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  node->declare_parameter("scan.topic", "/trigger_test_scan");
  node->declare_parameter("scan.type", "sensor_msgs/msg/LaserScan");
  auto handler = std::make_shared<easynav::PointPerceptionHandler>();
  handler->initialize(node, cbg, "scan");

  auto pub_node = rclcpp::Node::make_shared("trigger_test_pub");
  auto pub = pub_node->create_publisher<sensor_msgs::msg::LaserScan>(
    "/trigger_test_scan", rclcpp::SensorDataQoS().reliable());
  rclcpp::executors::SingleThreadedExecutor exe;
  exe.add_callback_group(cbg, node->get_node_base_interface());
  exe.add_node(pub_node);

  const auto start = std::chrono::steady_clock::now();
  while (pub->get_subscription_count() == 0 && std::chrono::steady_clock::now() - start < 2s) {
    exe.spin_some();
    rclcpp::sleep_for(10ms);
  }
  ASSERT_GT(pub->get_subscription_count(), 0u);

  auto nav_state = std::make_shared<easynav::NavState>();
  auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler->get_perception());
  ASSERT_NE(perception, nullptr);
  EXPECT_FALSE(handler->cycle_rt(nav_state)) << "no data yet";

  for (int sec = 1; sec <= 3; ++sec) {
    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "laser_static";
    scan.header.stamp = t(sec);
    scan.angle_min = -0.5f;
    scan.angle_increment = 0.5f;
    scan.angle_max = 0.5f;
    scan.range_min = 0.1f;
    scan.range_max = 10.0f;
    scan.ranges = {1.0f, 2.0f, 3.0f};
    pub->publish(scan);

    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (perception->stamp.nanoseconds() != t(sec).nanoseconds() &&
      std::chrono::steady_clock::now() < deadline)
    {
      exe.spin_some();
      rclcpp::sleep_for(5ms);
    }
    ASSERT_EQ(perception->stamp.nanoseconds(), t(sec).nanoseconds());

    int triggers = 0;
    for (int cycle = 0; cycle < 20; ++cycle) {  // RT cycles: sensors, then plugins fuse
      triggers += handler->cycle_rt(nav_state) ? 1 : 0;
      easynav::PointPerceptionsOpsView view(easynav::PointPerceptions{perception});
      view.fuse("base_link");
    }
    EXPECT_EQ(triggers, 1) << "scan at " << sec << " s";
  }
}

TEST_F(PointPerceptionTriggerTest, CopyKeepsNewData)
{
  easynav::PointPerception p;
  receive(p, "laser_static", 1);
  easynav::PointPerception copy(p);
  EXPECT_TRUE(copy.consume_new_data());
  EXPECT_TRUE(p.consume_new_data()) << "consuming the copy leaves the original";
}
