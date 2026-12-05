/*
 * Copyright (c) 2026, PhysicalFleet
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following
 * disclaimer in the documentation and/or other materials provided
 * with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived
 * from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_localization/navsat_transform.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

namespace
{

// Close to the central meridian of UTM zone 32, where the meridian convergence is negligible
constexpr double kLatitude = 45.0;
constexpr double kLongitude = 9.0;
// About 10 m east of kLongitude at kLatitude
constexpr double kLongitudeEast = kLongitude + 10.0 / 78846.8;

constexpr int64_t kNanosecondsPerSecond = 1000000000;

// Runs navsat_transform_node in simulated time, with a /clock publisher driven by the test
class NavSatTransformTimeJumpTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void TearDown() override
  {
    stop_clock_ = true;
    if (clock_thread_.joinable()) {
      clock_thread_.join();
    }
    jump_handler_.reset();
    executor_.reset();
    navsat_node_.reset();
    test_node_.reset();
  }

  void start(bool reset_on_time_jump)
  {
    test_node_ = rclcpp::Node::make_shared("navsat_transform_time_jump_test");

    // The node waits for the clock in its constructor, so /clock must already be published
    auto clock_pub = test_node_->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    clock_thread_ = std::thread(
      [this, clock_pub]() {
        while (!stop_clock_) {
          rosgraph_msgs::msg::Clock clock;
          clock.clock = rclcpp::Time(clock_ns_.load());
          clock_pub->publish(clock);
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      });

    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {
        rclcpp::Parameter("use_sim_time", true),
        rclcpp::Parameter("reset_on_time_jump", reset_on_time_jump),
        rclcpp::Parameter("use_odometry_yaw", true),
        rclcpp::Parameter("frequency", 50.0),
      });
    navsat_node_ = std::make_shared<robot_localization::NavSatTransform>(options);

    // Registered after the node's own jump callback, so it runs after it
    rcl_jump_threshold_t jump_threshold;
    jump_threshold.on_clock_change = false;
    jump_threshold.min_forward.nanoseconds = 0;
    jump_threshold.min_backward.nanoseconds = -1;
    jump_handler_ = navsat_node_->get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t &) {node_jumped_back_ = true;}, jump_threshold);

    odom_pub_ = test_node_->create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
    gps_pub_ = test_node_->create_publisher<sensor_msgs::msg::NavSatFix>("gps/fix", 10);
    gps_odom_sub_ = test_node_->create_subscription<nav_msgs::msg::Odometry>(
      "odometry/gps", 10,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {gps_odom_ = *msg;});

    // The GPS is mounted at the robot's origin, which is at the origin of odom
    tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(test_node_);
    geometry_msgs::msg::TransformStamped odom_to_base_link;
    odom_to_base_link.header.frame_id = "odom";
    odom_to_base_link.child_frame_id = "base_link";
    odom_to_base_link.transform.rotation.w = 1.0;
    tf_broadcaster_->sendTransform(odom_to_base_link);

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(navsat_node_);
    executor_->add_node(test_node_);
  }

  void setClock(double seconds)
  {
    clock_ns_ = static_cast<int64_t>(seconds * kNanosecondsPerSecond);
  }

  // The node's clock follows /clock in its own thread, so it can lag behind the test. Fixes
  // stamped after a jump must not be processed while the node's clock is still before it.
  bool waitUntilNodeJumpedBack()
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!node_jumped_back_ && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return node_jumped_back_;
  }

  // Publishes a GPS fix and a robot standing still at the odom origin, facing east, until the
  // GPS odometry computed from these fixes is received or a timeout, then returns its
  // position along x.
  std::optional<double> publishUntilGpsOdometry(double longitude)
  {
    const rclcpp::Time first_stamp(clock_ns_.load(), RCL_ROS_TIME);
    rclcpp::Time last_stamp = first_stamp;

    gps_odom_.reset();

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!receivedGpsOdometry(first_stamp, last_stamp) &&
      std::chrono::steady_clock::now() < deadline)
    {
      const rclcpp::Time now(clock_ns_.load(), RCL_ROS_TIME);
      last_stamp = now;

      nav_msgs::msg::Odometry odom;
      odom.header.stamp = now;
      odom.header.frame_id = "odom";
      odom.child_frame_id = "base_link";
      odom.pose.pose.orientation.w = 1.0;
      odom_pub_->publish(odom);

      sensor_msgs::msg::NavSatFix fix;
      fix.header.stamp = now;
      fix.header.frame_id = "base_link";
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
      fix.latitude = kLatitude;
      fix.longitude = longitude;
      fix.altitude = 100.0;
      gps_pub_->publish(fix);

      // Messages are published at about 20 Hz, in simulated time as in wall time
      executor_->spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      clock_ns_ += kNanosecondsPerSecond / 20;
    }

    if (!gps_odom_) {
      return std::nullopt;
    }
    EXPECT_NEAR(gps_odom_->pose.pose.position.y, 0.0, 0.1);
    return gps_odom_->pose.pose.position.x;
  }

  // GPS odometry stamped outside of the fixes published since first_stamp is older, possibly
  // from before a jump back in time, and is dropped
  bool receivedGpsOdometry(const rclcpp::Time & first_stamp, const rclcpp::Time & last_stamp)
  {
    if (gps_odom_) {
      const rclcpp::Time stamp(gps_odom_->header.stamp, RCL_ROS_TIME);
      if (stamp >= first_stamp && stamp <= last_stamp) {
        return true;
      }
      gps_odom_.reset();
    }
    return false;
  }

  // Lets the first fix define the datum, then moves the GPS 10 m east and jumps back in time
  void runBagLoop(bool reset_on_time_jump, double expected_x_after_jump)
  {
    setClock(100.0);
    start(reset_on_time_jump);

    auto x = publishUntilGpsOdometry(kLongitude);
    ASSERT_TRUE(x.has_value());
    EXPECT_NEAR(*x, 0.0, 0.1);

    x = publishUntilGpsOdometry(kLongitudeEast);
    ASSERT_TRUE(x.has_value());
    EXPECT_NEAR(*x, 10.0, 0.1);

    // The bag starts over
    setClock(50.0);
    ASSERT_TRUE(waitUntilNodeJumpedBack());
    x = publishUntilGpsOdometry(kLongitudeEast);
    ASSERT_TRUE(x.has_value());
    EXPECT_NEAR(*x, expected_x_after_jump, 0.1);
  }

  std::atomic<int64_t> clock_ns_{0};
  std::atomic<bool> stop_clock_{false};
  std::atomic<bool> node_jumped_back_{false};
  std::thread clock_thread_;

  rclcpp::Node::SharedPtr test_node_;
  std::shared_ptr<robot_localization::NavSatTransform> navsat_node_;
  rclcpp::JumpHandler::SharedPtr jump_handler_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gps_odom_sub_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  std::optional<nav_msgs::msg::Odometry> gps_odom_;
};

}  // namespace

TEST_F(NavSatTransformTimeJumpTest, ResetsTheDatumWhenTimeJumpsBack)
{
  // After the reset, the first fix after the jump is the new datum
  runBagLoop(true, 0.0);
}

TEST_F(NavSatTransformTimeJumpTest, KeepsTheDatumByDefault)
{
  runBagLoop(false, 10.0);
}
