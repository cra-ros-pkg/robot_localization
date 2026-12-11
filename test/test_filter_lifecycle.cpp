/*
 * Copyright (c) 2026 Clearpath Robotics
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following disclaimer
 * in the documentation and/or other materials provided with the
 * distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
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
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_localization/srv/set_pose.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

using namespace std::chrono_literals;

namespace
{
class FilterLifecycleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = rclcpp::Node::make_shared("test_filter_lifecycle");
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
      "lifecycle/odom", rclcpp::SensorDataQoS());
    set_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "set_pose", rclcpp::QoS(1));
    filtered_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "odometry/filtered", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        filtered_.push_back(*msg);
      });
    tf_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(10).best_effort(),
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        tf_count_ += msg->transforms.size();
      });

    enable_client_ = node_->create_client<std_srvs::srv::Empty>("enable");
    disable_client_ = node_->create_client<std_srvs::srv::Empty>("disable");
    set_pose_client_ = node_->create_client<robot_localization::srv::SetPose>("set_pose");

    ASSERT_TRUE(waitForService(enable_client_));
    ASSERT_TRUE(waitForService(disable_client_));
    ASSERT_TRUE(waitForService(set_pose_client_));
    ASSERT_TRUE(waitForConnections());
  }

  bool waitForService(rclcpp::ClientBase::SharedPtr client)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (client->service_is_ready()) {
        return true;
      }
      spinFor(20ms);
    }
    return false;
  }

  bool waitForConnections()
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      if (odom_pub_->get_subscription_count() > 0 &&
        set_pose_pub_->get_subscription_count() > 0 &&
        filtered_sub_->get_publisher_count() > 0)
      {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  void spinFor(const std::chrono::milliseconds duration)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(10ms);
    }
  }

  bool callEmptyService(const rclcpp::Client<std_srvs::srv::Empty>::SharedPtr & client)
  {
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    auto future = client->async_send_request(request);
    return rclcpp::spin_until_future_complete(node_, future, 5s) ==
           rclcpp::FutureReturnCode::SUCCESS;
  }

  bool setPoseService(const double x)
  {
    auto request = std::make_shared<robot_localization::srv::SetPose::Request>();
    request->pose = makePose(x);
    auto future = set_pose_client_->async_send_request(request);
    return rclcpp::spin_until_future_complete(node_, future, 5s) ==
           rclcpp::FutureReturnCode::SUCCESS;
  }

  geometry_msgs::msg::PoseWithCovarianceStamped makePose(const double x)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.stamp = node_->now();
    pose.header.frame_id = "odom";
    pose.pose.pose.position.x = x;
    pose.pose.pose.orientation.w = 1.0;
    pose.pose.covariance[0] = 1e-6;
    pose.pose.covariance[7] = 1e-6;
    pose.pose.covariance[14] = 1e-6;
    pose.pose.covariance[21] = 1e-6;
    pose.pose.covariance[28] = 1e-6;
    pose.pose.covariance[35] = 1e-6;
    return pose;
  }

  void publishOdom(const double x, const size_t count = 1)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = x;
    odom.pose.pose.orientation.w = 1.0;
    odom.pose.covariance[0] = 1e-6;
    odom.pose.covariance[7] = 1e-6;
    odom.pose.covariance[14] = 1e-6;

    for (size_t i = 0; i < count; ++i) {
      odom.header.stamp = node_->now();
      odom_pub_->publish(odom);
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(20ms);
    }
  }

  bool waitForLatestX(const double x, const size_t start_count)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      if (filtered_.size() > start_count &&
        std::abs(filtered_.back().pose.pose.position.x - x) < 0.05)
      {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr set_pose_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr filtered_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr enable_client_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr disable_client_;
  rclcpp::Client<robot_localization::srv::SetPose>::SharedPtr set_pose_client_;
  std::vector<nav_msgs::msg::Odometry> filtered_;
  size_t tf_count_ {0};
};

TEST_F(FilterLifecycleTest, DisabledEnableDisableAndSetPoseTransitions)
{
  // disabled_at_startup must prevent initialization and all output, including TF.
  publishOdom(100.0, 5);
  spinFor(200ms);
  EXPECT_TRUE(filtered_.empty());
  EXPECT_EQ(tf_count_, 0u);

  ASSERT_TRUE(callEmptyService(enable_client_));
  size_t output_count = filtered_.size();
  publishOdom(3.0, 10);
  ASSERT_TRUE(waitForLatestX(3.0, output_count));

  // Disable stops filtered odometry and TF and drops any queued sensor data.
  ASSERT_TRUE(callEmptyService(disable_client_));
  const size_t disabled_output_count = filtered_.size();
  const size_t disabled_tf_count = tf_count_;
  spinFor(150ms);
  EXPECT_EQ(filtered_.size(), disabled_output_count);
  EXPECT_EQ(tf_count_, disabled_tf_count);

  // Data received while disabled must not appear after an explicit enable.
  publishOdom(999.0, 10);
  ASSERT_TRUE(callEmptyService(enable_client_));
  spinFor(200ms);
  ASSERT_FALSE(filtered_.empty());
  // The estimate remains at its pre-disable value; the disabled-period sample
  // was ignored rather than fused.
  EXPECT_LT(std::abs(filtered_.back().pose.pose.position.x - 3.0), 0.05);

  output_count = filtered_.size();
  publishOdom(4.0, 10);
  ASSERT_TRUE(waitForLatestX(4.0, output_count));

  // A set_pose topic message clears prior state and implicitly re-enables,
  // preserving the Clearpath ROS 1 tracker contract.
  ASSERT_TRUE(callEmptyService(disable_client_));
  publishOdom(999.0, 10);
  const size_t before_topic_set = filtered_.size();
  auto topic_pose = makePose(10.0);
  set_pose_pub_->publish(topic_pose);
  ASSERT_TRUE(waitForLatestX(10.0, before_topic_set));

  // The set_pose service must have the same reset-and-enable behavior.
  ASSERT_TRUE(callEmptyService(disable_client_));
  ASSERT_TRUE(setPoseService(20.0));
  const size_t before_service_set = filtered_.size();
  spinFor(80ms);
  ASSERT_TRUE(waitForLatestX(20.0, before_service_set));

  // Repeated enable/disable requests are safe and idempotent.
  ASSERT_TRUE(callEmptyService(enable_client_));
  ASSERT_TRUE(callEmptyService(enable_client_));
  ASSERT_TRUE(callEmptyService(disable_client_));
  ASSERT_TRUE(callEmptyService(disable_client_));
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
