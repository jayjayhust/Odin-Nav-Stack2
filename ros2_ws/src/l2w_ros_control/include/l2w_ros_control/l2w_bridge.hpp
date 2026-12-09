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
 * @file l2w_bridge.hpp
 * @brief ROS-agnostic control/odometry state machine for the L2-W body.
 *
 * Threading contract: SDK callbacks only copy the latest sample and latch
 * flags. `step()` is the single thread that calls the SDK and dispatches zero
 * velocity, so a callback never blocks the vendor I/O thread.
 */
#ifndef L2W_ROS_CONTROL_L2W_BRIDGE_HPP
#define L2W_ROS_CONTROL_L2W_BRIDGE_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "l2w_ros_control/l2w_sdk.hpp"
#include "l2w_ros_control/l2w_types.hpp"

namespace l2w_ros_control
{

using SteadyNowFn = std::function<std::chrono::steady_clock::time_point()>;

struct BridgeConfig
{
  SdkConnection connection;      // host / UDP 8082 / WebSocket 8081, timeout
  double max_linear_vel = 0.6;   // [m/s] clamp for vx and vy
  double max_angular_vel = 0.8;  // [rad/s] clamp for yaw rate
  double cmd_vel_timeout = 0.5;  // [s] command watchdog; zero velocity on expiry
  double state_timeout = 1.0;    // [s] McData staleness; odometry + motion gated
  bool auto_stand = true;        // issue StandUp once when not in a driveable posture
  bool require_control = true;   // TakeControl before the first command
  int sdk_timeout_ms = 2000;     // Connect/TakeControl timeout passed to the adapter
  int mc_rate_hz = 50;           // SetMcConfig rate
  double move_rate_hz = 20.0;    // [Hz] documented 10-20 Hz MoveVelocity cadence; 0 = every step
};

/** @brief Vendor world pose copied into `nav_msgs/Odometry`; never anchored to `map`. */
struct OdometrySample
{
  int64_t stamp_ns = 0;
  Pose pose;
  Vector3d body_velocity;
  Vector3d body_angular_velocity;
  Vector3d world_velocity;
  bool anchored = false;  // always false until a map->odom correction is measured
};

struct BridgeStatus
{
  bool connected = false;
  bool has_control = false;
  bool fault_blocking = false;
  bool estop = false;
  bool motion_enabled = false;
  bool mc_stale = true;
  bool odom_anchored = false;
  bool vendor_backed = false;
  bool compatibility_checked = false;  // firmware/SDK compatibility is a bring-up check
  DeviceType device_type = DeviceType::Unknown;
  MotionStatus motion_status = MotionStatus::Unknown;
  ControlSource control_source = ControlSource::Unknown;
  FaultLevel fault_level = FaultLevel::None;
  SdkResult last_result = SdkResult::Ok;
  std::string last_reason = "init";
  double battery_soc = -1.0;
  uint64_t move_commands = 0;
  uint64_t zero_commands = 0;
  uint64_t odometry_samples = 0;
};

class BridgeOutput
{
public:
  virtual ~BridgeOutput() = default;
  virtual void publishOdometry(const OdometrySample& sample) = 0;
  virtual void publishRobotState(const RobotState& state) = 0;
};

class L2Bridge
{
public:
  L2Bridge(std::unique_ptr<L2Sdk> sdk, BridgeConfig config, BridgeOutput* output,
           SteadyNowFn now_fn = [] { return std::chrono::steady_clock::now(); });
  ~L2Bridge();

  L2Bridge(const L2Bridge&) = delete;
  L2Bridge& operator=(const L2Bridge&) = delete;

  /** @brief Connect, take control (when required) and enable McData. */
  bool init();

  /** @brief Store a body-frame command. Called from the ROS callback; never calls the SDK. */
  void setCommand(double vx, double vy, double yaw_rate);

  /** @brief One control cycle at `control_rate`: gating, posture, watchdog, dispatch. */
  void step();

  /** @brief Send zero velocity, release control and disconnect. */
  void shutdown();

  /** @brief Thread-safe snapshot; the node's status timer runs on its own thread. */
  BridgeStatus status() const
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return status_;
  }
  RobotState robotState() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return robot_state_;
  }

private:
  void onMcData(const McData& sample);
  void onRobotState(const RobotState& state);
  void onFault(const FaultData& fault);
  void onControlLost();

  bool driveablePosture() const;
  void ensureControl(std::chrono::steady_clock::time_point now, BridgeStatus& status);
  SdkResult sendZero(const char* reason, BridgeStatus& status);
  void setResult(SdkResult result, BridgeStatus& status);
  void commitStatus(BridgeStatus status);

  std::unique_ptr<L2Sdk> sdk_;
  BridgeConfig config_;
  BridgeOutput* output_;
  SteadyNowFn now_fn_;

  mutable std::mutex status_mutex_;  // guards status_
  mutable std::mutex state_mutex_;   // guards robot_state_
  std::mutex cmd_mutex_;             // guards the command sample
  std::mutex mc_mutex_;              // guards mc_ and its arrival time

  RobotState robot_state_;
  FaultData last_fault_;
  McData mc_;
  bool have_mc_ = false;
  int64_t last_published_stamp_ = 0;
  int64_t last_state_stamp_ = -1;
  std::chrono::steady_clock::time_point mc_arrival_{};

  double cmd_vx_ = 0.0;
  double cmd_vy_ = 0.0;
  double cmd_yaw_rate_ = 0.0;
  std::chrono::steady_clock::time_point last_cmd_{};
  bool has_cmd_ = false;

  std::atomic<bool> control_lost_{false};
  std::atomic<bool> fault_blocking_{false};
  bool stand_requested_ = false;
  bool initialized_ = false;
  bool shut_down_ = false;
  bool have_move_sent_ = false;
  std::chrono::steady_clock::time_point last_control_attempt_{};
  std::chrono::steady_clock::time_point last_move_sent_{};

  BridgeStatus status_;
};

}  // namespace l2w_ros_control

#endif  // L2W_ROS_CONTROL_L2W_BRIDGE_HPP
