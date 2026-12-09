/*
 * Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *   http://www.apache.org/licenses/LICENSE-2.0
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file l2w_node.cpp
 * @brief ROS 2 front end of the 钢镚 L2-W bridge.
 *
 * Publishes `nav_msgs/Odometry` and `odom -> base_link` from the vendor
 * `OnMcData` stream, mirrors `RobotState` as JSON, and subscribes to `/cmd_vel`.
 * The vendor world frame is dead reckoning only: `odom_anchored` is always
 * false and nothing here touches the `map` pose owned by Odin1 MindSLAM.
 */
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "l2w_ros_control/l2w_bridge.hpp"
#include "l2w_ros_control/l2w_mock_sdk.hpp"
#include "l2w_ros_control/l2w_sdk.hpp"

namespace l2w_ros_control
{
namespace
{

std::string jsonEscape(const std::string& text)
{
  std::string out;
  out.reserve(text.size());
  for (char c : text)
  {
    switch (c)
    {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        out.push_back(c);
    }
  }
  return out;
}

}  // namespace

class L2wNode : public rclcpp::Node, public BridgeOutput
{
public:
  L2wNode() : rclcpp::Node("l2w_bridge")
  {
    backend_ = declare_parameter("backend", "mock");
    host_ = declare_parameter("host", "");
    const int udp_port = static_cast<int>(declare_parameter("udp_port", 8082));
    const int ws_port = static_cast<int>(declare_parameter("ws_port", 8081));
    const std::string device_type = declare_parameter("device_type", "L2");
    const std::string cmd_vel_topic = declare_parameter("cmd_vel_topic", "/cmd_vel");
    odom_topic_ = declare_parameter("odom_topic", "/l2w/odometry");
    odom_frame_ = declare_parameter("odom_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_link");
    publish_tf_ = declare_parameter("publish_tf", true);
    const double control_rate = declare_parameter("control_rate", 50.0);
    const double publish_rate = declare_parameter("publish_rate", 1.0);
    const int sdk_timeout = static_cast<int>(declare_parameter("sdk_timeout", 2000));
    const int mc_rate_hz = static_cast<int>(declare_parameter("mc_rate_hz", 50));
    const double move_rate_hz = declare_parameter("move_rate_hz", 20.0);

    BridgeConfig config;
    config.max_linear_vel = declare_parameter("max_linear_vel", 0.6);
    config.max_angular_vel = declare_parameter("max_angular_vel", 0.8);
    config.cmd_vel_timeout = declare_parameter("cmd_vel_timeout", 0.5);
    config.state_timeout = declare_parameter("state_timeout", 1.0);
    config.auto_stand = declare_parameter("auto_stand", true);
    config.require_control = declare_parameter("require_control", true);
    config.sdk_timeout_ms = sdk_timeout;
    config.mc_rate_hz = mc_rate_hz;
    config.move_rate_hz = move_rate_hz;
    config.connection.host = host_.empty() ? envOrDefault("L2W_ROBOT_IP", "") : host_;
    config.connection.udp_port = static_cast<uint16_t>(udp_port);
    config.connection.ws_port = static_cast<uint16_t>(ws_port);
    config.connection.timeout_ms = sdk_timeout;

    std::unique_ptr<L2Sdk> sdk;
    if (backend_ == "mock")
    {
      MockOptions options;
      options.mc_rate_hz = static_cast<double>(mc_rate_hz);
      options.auto_tick = true;
      options.device_type = parseDeviceType(device_type);
      sdk = std::make_unique<MockL2Sdk>(options);
      RCLCPP_WARN(get_logger(),
                  "backend=mock: synthetic %d Hz McData, planar point-robot integration; "
                  "NOT hardware",
                  mc_rate_hz);
    }
    else if (backend_ == "vendor")
    {
      sdk = makeVendorL2Sdk();
      if (!sdk)
      {
        RCLCPP_ERROR(get_logger(),
                     "backend=vendor but the Genisom L2 adapter is not compiled in; "
                     "publishing valid=false. See src/vendor/README.md");
      }
      if (config.connection.host.empty())
      {
        RCLCPP_ERROR(get_logger(),
                     "backend=vendor requires host:=<robot ip> or L2W_ROBOT_IP");
      }
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "unknown backend '%s' (expected mock|vendor)", backend_.c_str());
    }

    bridge_ = std::make_unique<L2Bridge>(std::move(sdk), config, this);
    const bool ready = bridge_->init();
    if (!ready)
    {
      RCLCPP_WARN(get_logger(),
                  "bridge init not ready (%s); status keeps publishing, motion stays disabled",
                  toString(bridge_->status().last_result).c_str());
    }

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/l2w/status", 10);
    robot_state_pub_ = create_publisher<std_msgs::msg::String>("/l2w/robot_state", 10);
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic, 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(cmd_mutex_);
          bridge_->setCommand(msg->linear.x, msg->linear.y, msg->angular.z);
        });

    if (publish_tf_)
    {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    const auto status_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / (publish_rate > 0.0 ? publish_rate : 1.0)));
    status_timer_ = create_wall_timer(status_period, [this]() { publishStatus(); });

    // Blocking SDK calls must never run in an executor callback: the control
    // loop owns its own thread, so cmd_vel and status keep flowing while a
    // vendor call is in flight.
    control_thread_ = std::thread([this, control_rate]() { controlLoop(control_rate); });

    RCLCPP_INFO(get_logger(),
                "l2w bridge up: backend=%s odom=%s tf=%s->%s publish_tf=%s",
                backend_.c_str(), odom_topic_.c_str(), odom_frame_.c_str(),
                base_frame_.c_str(), publish_tf_ ? "true" : "false");
  }

  ~L2wNode() override
  {
    control_running_.store(false);
    if (control_thread_.joinable())
    {
      control_thread_.join();
    }
    if (bridge_)
    {
      bridge_->shutdown();
    }
  }

  void publishOdometry(const OdometrySample& sample) override
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = rclcpp::Time(sample.stamp_ns);
    msg.header.frame_id = odom_frame_;
    msg.child_frame_id = base_frame_;
    msg.pose.pose.position.x = sample.pose.position.x;
    msg.pose.pose.position.y = sample.pose.position.y;
    msg.pose.pose.position.z = sample.pose.position.z;
    msg.pose.pose.orientation.w = sample.pose.orientation.w;
    msg.pose.pose.orientation.x = sample.pose.orientation.x;
    msg.pose.pose.orientation.y = sample.pose.orientation.y;
    msg.pose.pose.orientation.z = sample.pose.orientation.z;
    msg.twist.twist.linear.x = sample.body_velocity.x;
    msg.twist.twist.linear.y = sample.body_velocity.y;
    msg.twist.twist.linear.z = sample.body_velocity.z;
    msg.twist.twist.angular.x = sample.body_angular_velocity.x;
    msg.twist.twist.angular.y = sample.body_angular_velocity.y;
    msg.twist.twist.angular.z = sample.body_angular_velocity.z;
    // The vendor McData sample carries no covariance; it stays zero and the
    // pose is labelled unanchored instead of guessed.
    odom_pub_->publish(msg);

    if (publish_tf_ && tf_broadcaster_)
    {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = msg.header.stamp;
      tf.header.frame_id = odom_frame_;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = sample.pose.position.x;
      tf.transform.translation.y = sample.pose.position.y;
      tf.transform.translation.z = sample.pose.position.z;
      tf.transform.rotation.w = sample.pose.orientation.w;
      tf.transform.rotation.x = sample.pose.orientation.x;
      tf.transform.rotation.y = sample.pose.orientation.y;
      tf.transform.rotation.z = sample.pose.orientation.z;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  void publishRobotState(const RobotState& state) override
  {
    std::ostringstream out;
    out << "{\"schema\":\"l2w_robot_state/v1\""
        << ",\"stamp_ns\":" << state.stamp_ns << ",\"battery_soc\":" << state.battery_soc
        << ",\"motion_status\":\"" << toString(state.motion_status) << "\""
        << ",\"control_source\":\"" << toString(state.control_source) << "\""
        << ",\"software_emergency_stop\":" << (state.software_emergency_stop ? "true" : "false")
        << ",\"joints\":[";
    for (size_t i = 0; i < state.joint_names.size(); ++i)
    {
      const double temperature = i < state.joint_temperatures_c.size()
                                     ? state.joint_temperatures_c[i]
                                     : -1.0;
      if (i != 0)
      {
        out << ',';
      }
      out << "{\"name\":\"" << jsonEscape(state.joint_names[i]) << "\",\"temp_c\":" << temperature
          << '}';
    }
    out << "]}";
    std_msgs::msg::String msg;
    msg.data = out.str();
    robot_state_pub_->publish(msg);
  }

private:
  static std::string envOrDefault(const char* name, const std::string& fallback)
  {
    const char* value = std::getenv(name);
    return (value != nullptr && *value != '\0') ? std::string(value) : fallback;
  }

  void controlLoop(double rate_hz)
  {
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / (rate_hz > 0.0 ? rate_hz : 50.0)));
    auto next = std::chrono::steady_clock::now();
    while (control_running_.load() && rclcpp::ok())
    {
      if (bridge_)
      {
        bridge_->step();
      }
      next += period;
      const auto now = std::chrono::steady_clock::now();
      if (next < now)
      {
        // A slow SDK call consumed the budget; retime instead of bursting.
        next = now + period;
      }
      std::this_thread::sleep_until(next);
    }
  }

  void publishStatus()
  {
    if (!bridge_)
    {
      return;
    }
    const BridgeStatus st = bridge_->status();
    const RobotState rs = bridge_->robotState();
    std::ostringstream out;
    out << "{\"schema\":\"l2w_status/v1\""
        << ",\"backend\":\"" << jsonEscape(backend_) << "\""
        << ",\"vendor_backed\":" << (st.vendor_backed ? "true" : "false")
        << ",\"device_type\":\"" << toString(st.device_type) << "\""
        << ",\"valid\":" << (st.connected ? "true" : "false")
        << ",\"connected\":" << (st.connected ? "true" : "false")
        << ",\"has_control\":" << (st.has_control ? "true" : "false")
        << ",\"motion_enabled\":" << (st.motion_enabled ? "true" : "false")
        << ",\"mc_stale\":" << (st.mc_stale ? "true" : "false")
        << ",\"odom_anchored\":false"
        << ",\"compatibility_checked\":" << (st.compatibility_checked ? "true" : "false")
        << ",\"fault_level\":\"" << toString(st.fault_level) << "\""
        << ",\"fault_blocking\":" << (st.fault_blocking ? "true" : "false")
        << ",\"software_emergency_stop\":" << (st.estop ? "true" : "false")
        << ",\"motion_status\":\"" << toString(st.motion_status) << "\""
        << ",\"control_source\":\"" << toString(st.control_source) << "\""
        << ",\"battery_soc\":" << st.battery_soc
        << ",\"last_result\":\"" << toString(st.last_result) << "\""
        << ",\"last_reason\":\"" << jsonEscape(st.last_reason) << "\""
        << ",\"move_commands\":" << st.move_commands
        << ",\"zero_commands\":" << st.zero_commands
        << ",\"odometry_samples\":" << st.odometry_samples
        << ",\"tf_published\":" << (publish_tf_ ? "true" : "false")
        << ",\"sensors\":{\"status\":\"documented_base_only\",\"runtime\":\"unconfirmed\","
           "\"stereo_camera\":\"present\",\"imu\":\"present\",\"fill_light\":\"present\""
        << ",\"surround_camera\":\"absent\",\"lidar_3d\":\"absent\",\"gps_rtk\":\"absent\""
        << ",\"hard_estop\":\"absent\",\"dino_v3\":\"unconfigured\"}"
        << ",\"joint_names\":[";
    for (size_t i = 0; i < rs.joint_names.size(); ++i)
    {
      if (i != 0)
      {
        out << ',';
      }
      out << '"' << jsonEscape(rs.joint_names[i]) << '"';
    }
    out << "]}";
    std_msgs::msg::String msg;
    msg.data = out.str();
    status_pub_->publish(msg);
  }

  std::string backend_;
  std::string host_;
  std::string odom_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  bool publish_tf_ = true;

  std::mutex cmd_mutex_;
  std::unique_ptr<L2Bridge> bridge_;
  std::atomic<bool> control_running_{true};
  std::thread control_thread_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr robot_state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace l2w_ros_control

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<l2w_ros_control::L2wNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
