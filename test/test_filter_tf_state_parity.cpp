// Copyright (c) 2026 Clearpath Robotics
// SPDX-License-Identifier: BSD-3-Clause
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/accel_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

using namespace std::chrono_literals;

namespace
{
const std::vector<std::string> kCases = {
  "default", "explicit_false", "inverse", "no_tf", "map_default", "map_inverse",
  "guard_default", "guard_limited", "guard_equal", "guard_bad_length", "guard_nonfinite",
  "guard_infinity", "guard_cycle", "guard_cycle_control", "guard_covariance"};

class TfStateParity : public ::testing::Test
{
protected:
  using Odom = nav_msgs::msg::Odometry;
  using Transform = geometry_msgs::msg::TransformStamped;

  void SetUp() override
  {
    node_ = rclcpp::Node::make_shared("tf_state_parity_test_driver");
    executor_.add_node(node_);
    for (const auto & name : kCases) {
      inputs_[name] = node_->create_publisher<Odom>("/" + name + "/input", 10);
      outputs_[name] = node_->create_subscription<Odom>(
        "/" + name + "/odometry/filtered", 10,
        [this, name](const Odom::SharedPtr msg) {latest_[name] = *msg;});
    }
    tf_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100).best_effort(),
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        for (const auto & transform : msg->transforms) {
          transforms_[transform.header.frame_id + "/" + transform.child_frame_id] = transform;
        }
      });
    static_pub_ = node_->create_publisher<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(1).transient_local().reliable());
    accel_sub_ = node_->create_subscription<geometry_msgs::msg::AccelWithCovarianceStamped>(
      "/guard_covariance/accel/filtered", 10,
      [this](const geometry_msgs::msg::AccelWithCovarianceStamped::SharedPtr msg) {
        acceleration_ = *msg;
        have_acceleration_ = true;
      });

    ASSERT_TRUE(waitUntil([this]() {
        for (const auto & name : kCases) {
          if (inputs_.at(name)->get_subscription_count() == 0 ||
          outputs_.at(name)->get_publisher_count() == 0)
          {
            return false;
          }
        }
        return static_pub_->get_subscription_count() >= 2;
      }, 15s)) << "Filter publishers/subscribers did not appear";

    // Both map-mode filters receive a nonidentity, static odom->base transform.
    tf2_msgs::msg::TFMessage static_message;
    for (const auto & name : {std::string("map_default"), std::string("map_inverse")}) {
      Transform transform;
      transform.header.stamp = node_->now();
      transform.header.frame_id = name + "_odom";
      transform.child_frame_id = name + "_base";
      transform.transform.translation.x = 0.8;
      transform.transform.translation.y = -0.3;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, -0.4);
      transform.transform.rotation = tf2::toMsg(q);
      static_message.transforms.push_back(transform);
    }
    static_pub_->publish(static_message);
  }

  bool waitUntil(const std::function<bool()> & condition, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (condition()) {
        return true;
      }
      executor_.spin_once(20ms);
    }
    return condition();
  }

  rclcpp::Time publish(
    const std::string & name, double x, double covariance = 1e-9,
    rclcpp::Time stamp = rclcpp::Time(0, 0, RCL_ROS_TIME))
  {
    Odom msg;
    msg.header.stamp = stamp.nanoseconds() == 0 ? node_->now() : stamp;
    msg.header.frame_id = name +
      (name == "map_default" || name == "map_inverse" ? "_map" : "_odom");
    msg.child_frame_id = name + "_base";
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = -1.0;
    msg.pose.pose.position.z = 0.6;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, 0.7);
    msg.pose.pose.orientation = tf2::toMsg(q);
    for (size_t i = 0; i < 6; ++i) {
      msg.pose.covariance[i * 6 + i] = covariance;
    }
    inputs_.at(name)->publish(msg);
    return rclcpp::Time(msg.header.stamp);
  }

  bool waitForStamp(const std::string & name, const rclcpp::Time & stamp)
  {
    return waitUntil([this, &name, &stamp]() {
               auto it = latest_.find(name);
               return it != latest_.end() && rclcpp::Time(it->second.header.stamp) >= stamp;
             }, 5s);
  }

  static tf2::Transform asTf(const Odom & odom)
  {
    tf2::Transform result;
    tf2::fromMsg(odom.pose.pose, result);
    return result;
  }

  void expectTransform(const Transform & actual, const tf2::Transform & expected)
  {
    const auto & t = actual.transform.translation;
    EXPECT_NEAR(t.x, expected.getOrigin().x(), 1e-5);
    EXPECT_NEAR(t.y, expected.getOrigin().y(), 1e-5);
    EXPECT_NEAR(t.z, expected.getOrigin().z(), 1e-5);
    tf2::Quaternion q;
    tf2::fromMsg(actual.transform.rotation, q);
    // q and -q represent the same orientation.
    EXPECT_NEAR(std::abs(q.dot(expected.getRotation())), 1.0, 1e-5);
  }

  void expectSameEstimate(const Odom & actual, const Odom & expected)
  {
    EXPECT_NEAR(actual.pose.pose.position.x, expected.pose.pose.position.x, 1e-10);
    EXPECT_NEAR(actual.pose.pose.position.y, expected.pose.pose.position.y, 1e-10);
    EXPECT_NEAR(actual.pose.pose.position.z, expected.pose.pose.position.z, 1e-10);
    EXPECT_NEAR(actual.pose.pose.orientation.x, expected.pose.pose.orientation.x, 1e-10);
    EXPECT_NEAR(actual.pose.pose.orientation.y, expected.pose.pose.orientation.y, 1e-10);
    EXPECT_NEAR(actual.pose.pose.orientation.z, expected.pose.pose.orientation.z, 1e-10);
    EXPECT_NEAR(actual.pose.pose.orientation.w, expected.pose.pose.orientation.w, 1e-10);
    EXPECT_NEAR(actual.twist.twist.linear.x, expected.twist.twist.linear.x, 1e-10);
    EXPECT_NEAR(actual.twist.twist.linear.y, expected.twist.twist.linear.y, 1e-10);
    EXPECT_NEAR(actual.twist.twist.linear.z, expected.twist.twist.linear.z, 1e-10);
    EXPECT_NEAR(actual.twist.twist.angular.x, expected.twist.twist.angular.x, 1e-10);
    EXPECT_NEAR(actual.twist.twist.angular.y, expected.twist.twist.angular.y, 1e-10);
    EXPECT_NEAR(actual.twist.twist.angular.z, expected.twist.twist.angular.z, 1e-10);
    for (size_t i = 0; i < actual.pose.covariance.size(); ++i) {
      EXPECT_NEAR(actual.pose.covariance[i], expected.pose.covariance[i], 1e-10) << i;
      EXPECT_NEAR(actual.twist.covariance[i], expected.twist.covariance[i], 1e-10) << i;
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::map<std::string, rclcpp::Publisher<Odom>::SharedPtr> inputs_;
  std::map<std::string, rclcpp::Subscription<Odom>::SharedPtr> outputs_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr accel_sub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr static_pub_;
  std::map<std::string, Odom> latest_;
  std::map<std::string, Transform> transforms_;
  geometry_msgs::msg::AccelWithCovarianceStamped acceleration_;
  bool have_acceleration_ {false};
};

TEST_F(TfStateParity, BroadcastAndCycleGuard)
{
  rclcpp::Time covariance_start(0, 0, RCL_ROS_TIME);
  for (const auto & name : kCases) {
    const bool guard = name.find("guard_") == 0;
    const auto stamp = publish(name, guard ? 0.0 : 2.0);
    ASSERT_TRUE(waitForStamp(name, stamp)) << name << " did not initialize";
    if (name == "guard_covariance") {
      covariance_start = stamp;
    }
  }

  const std::vector<std::string> keys = {
    "default_odom/default_base", "inverse_base/inverse_odom",
    "map_default_map/map_default_odom", "map_inverse_odom/map_inverse_map",
    "explicit_false_odom/explicit_false_base"};
  EXPECT_TRUE(waitUntil([this, &keys]() {
      return std::all_of(keys.begin(), keys.end(), [this](const std::string & key) {
               return transforms_.count(key) != 0;
             });
    }, 8s)) << "Expected TF broadcasts not received";

  if (transforms_.count(keys[0])) {
    expectTransform(transforms_.at(keys[0]), asTf(latest_.at("default")));
  }
  if (transforms_.count(keys[1])) {
    expectTransform(transforms_.at(keys[1]), asTf(latest_.at("inverse")).inverse());
  }
  if (transforms_.count(keys[4])) {
    expectTransform(transforms_.at(keys[4]), asTf(latest_.at("explicit_false")));
  }
  expectSameEstimate(latest_.at("inverse"), latest_.at("default"));
  expectSameEstimate(latest_.at("explicit_false"), latest_.at("default"));
  expectSameEstimate(latest_.at("no_tf"), latest_.at("default"));
  EXPECT_EQ(latest_.at("inverse").header.frame_id, "inverse_odom");
  EXPECT_EQ(latest_.at("inverse").child_frame_id, "inverse_base");

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, -0.4);
  const tf2::Transform odom_base(q, tf2::Vector3(0.8, -0.3, 0.0));
  if (transforms_.count(keys[2])) {
    expectTransform(
      transforms_.at(keys[2]), asTf(latest_.at("map_default")) * odom_base.inverse());
  }
  if (transforms_.count(keys[3])) {
    expectTransform(
      transforms_.at(keys[3]), (asTf(latest_.at("map_inverse")) * odom_base.inverse()).inverse());
  }
  expectSameEstimate(latest_.at("map_inverse"), latest_.at("map_default"));

  // Give any incorrect no_tf broadcast time to arrive; filter output above
  // proves that this instance is initialized and actually running.
  EXPECT_FALSE(waitUntil([this]() {
      return transforms_.count("no_tf_odom/no_tf_base") ||
             transforms_.count("no_tf_base/no_tf_odom") ||
             transforms_.count("inverse_odom/inverse_base") ||
             transforms_.count("map_inverse_map/map_inverse_odom");
    }, 300ms));

  // Prediction can corrupt covariance without corrupting the state. The
  // NaN process noise is confined to the unmeasured z acceleration variance.
  ASSERT_TRUE(waitUntil([this, &covariance_start]() {
      return have_acceleration_ &&
             rclcpp::Time(acceleration_.header.stamp) >=
             covariance_start + rclcpp::Duration::from_seconds(0.5);
    }, 5s));
  EXPECT_TRUE(std::isfinite(latest_.at("guard_covariance").pose.pose.position.x));
  EXPECT_TRUE(std::isfinite(acceleration_.accel.covariance[14]));

  // An ordinary below-limit update is accepted.
  auto stamp = publish("guard_limited", 0.1);
  ASSERT_TRUE(waitForStamp("guard_limited", stamp));
  const auto accepted = latest_.at("guard_limited");
  EXPECT_GT(accepted.pose.pose.position.x, 0.03);
  EXPECT_LT(accepted.pose.pose.position.x, 0.5);

  // Both signs of a large cycle delta must restore state AND covariance.
  for (double value : {10.0, -10.0}) {
    stamp = publish("guard_limited", value);
    ASSERT_TRUE(waitForStamp("guard_limited", stamp));
    expectSameEstimate(latest_.at("guard_limited"), accepted);
  }
  stamp = publish("guard_limited", 0.2);
  ASSERT_TRUE(waitForStamp("guard_limited", stamp));
  EXPECT_GT(latest_.at("guard_limited").pose.pose.position.x,
    accepted.pose.pose.position.x + 0.01);

  // Zero delta is exactly equal to a zero limit: this must also reject.
  const auto equal_before = latest_.at("guard_equal");
  stamp = publish("guard_equal", 10.0);
  ASSERT_TRUE(waitForStamp("guard_equal", stamp));
  expectSameEstimate(latest_.at("guard_equal"), equal_before);

  // Unspecified and malformed limits both use permissive defaults.
  for (const auto & name : {std::string("guard_default"), std::string("guard_bad_length")}) {
    stamp = publish(name, 10.0);
    ASSERT_TRUE(waitForStamp(name, stamp));
    EXPECT_GT(latest_.at(name).pose.pose.position.x, 1.0) << name;
  }

  // Queue two future-dated measurements for the same timer cycle. Each
  // correction is below the limit, but their combined change exceeds it.
  // The unbounded instance proves that both messages actually took effect.
  const auto cycle_before = latest_.at("guard_cycle");
  const auto future = node_->now() + rclcpp::Duration::from_seconds(1.0);
  for (const auto & name : {std::string("guard_cycle"), std::string("guard_cycle_control")}) {
    publish(name, 0.3, 1e-9, future);
    publish(name, 0.8, 1e-9, future + rclcpp::Duration(0, 1000));
  }
  const auto second_stamp = future + rclcpp::Duration(0, 1000);
  ASSERT_TRUE(waitForStamp("guard_cycle_control", second_stamp));
  ASSERT_TRUE(waitForStamp("guard_cycle", second_stamp));
  EXPECT_GT(latest_.at("guard_cycle_control").pose.pose.position.x, 0.5);
  EXPECT_LT(latest_.at("guard_cycle_control").pose.pose.position.x, 0.8);
  expectSameEstimate(latest_.at("guard_cycle"), cycle_before);

  // A nonfinite sensor covariance drives the real EKF correction nonfinite;
  // the cycle guard must roll back and permit a subsequent valid correction.
  for (const auto & input : {
      std::make_pair(std::string("guard_nonfinite"), std::numeric_limits<double>::quiet_NaN()),
      std::make_pair(std::string("guard_infinity"), std::numeric_limits<double>::infinity())})
  {
    const auto finite_before = latest_.at(input.first);
    stamp = publish(input.first, 1.0, input.second);
    ASSERT_TRUE(waitForStamp(input.first, stamp));
    expectSameEstimate(latest_.at(input.first), finite_before);
    stamp = publish(input.first, 0.2);
    ASSERT_TRUE(waitForStamp(input.first, stamp));
    EXPECT_GT(latest_.at(input.first).pose.pose.position.x, 0.03);
    EXPECT_TRUE(std::isfinite(latest_.at(input.first).pose.covariance[0]));
  }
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
