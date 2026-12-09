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
 * @file l2w_mock_sdk.hpp
 * @brief Scripted `L2Sdk` used for unit tests and the `backend:=mock` node mode.
 *
 * The mock is **not** a simulator of the robot. It reproduces the documented
 * callback *shape* (50 Hz `McData`, periodic `RobotState`) and integrates a
 * body-frame velocity command into the vendor-style world pose with a planar
 * point-robot model, so the odometry/TF chain can be checked numerically. The
 * values are synthetic.
 */
#ifndef L2W_ROS_CONTROL_L2W_MOCK_SDK_HPP
#define L2W_ROS_CONTROL_L2W_MOCK_SDK_HPP

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "l2w_ros_control/l2w_sdk.hpp"

namespace l2w_ros_control
{

struct MockOptions
{
  double mc_rate_hz = 50.0;
  bool auto_tick = false;        // start a thread that calls tick() at mc_rate_hz
  bool loopback = false;         // send each McData frame over UDP to loopback_host:port
  std::string loopback_host = "127.0.0.1";
  uint16_t loopback_port = 0;
  double initial_x = 0.0;
  double initial_y = 0.0;
  double initial_yaw = 0.0;
  DeviceType device_type = DeviceType::L2;
};

struct MoveCall
{
  double vx = 0.0;
  double vy = 0.0;
  double yaw_rate = 0.0;
};

class MockL2Sdk : public L2Sdk
{
public:
  explicit MockL2Sdk(const MockOptions& options = {});
  ~MockL2Sdk() override;

  MockL2Sdk(const MockL2Sdk&) = delete;
  MockL2Sdk& operator=(const MockL2Sdk&) = delete;

  // L2Sdk surface ---------------------------------------------------------
  SdkResult connect(const SdkConnection& connection, const SdkCallbacks& callbacks,
                    int timeout_ms) override;
  void disconnect(bool blocking) override;
  SdkResult takeControl(int timeout_ms) override;
  SdkResult releaseControl(int timeout_ms) override;
  SdkResult setMcConfig(bool enable, int rate_hz) override;
  SdkResult moveVelocity(double vx, double vy, double yaw_rate, int timeout_ms) override;
  SdkResult softEmergencyStop(int timeout_ms) override;
  SdkResult standUp(int timeout_ms) override;
  SdkResult balanceStandUp(int timeout_ms) override;
  SdkResult setMotionMode(MotionMode mode, int timeout_ms) override;

  bool connected() const override
  {
    return connected_.load();
  }
  bool hasControl() const override
  {
    return has_control_.load();
  }
  DeviceType deviceType() const override
  {
    return options_.device_type;
  }
  bool vendorBacked() const override
  {
    return false;
  }

  // Test / mock controls ---------------------------------------------------
  /** @brief Emit one McData (and every 10th call a RobotState) and integrate the command. */
  void tick(double dt);

  void setMotionStatus(MotionStatus status);
  void setSoftwareEmergencyStop(bool active);
  void setBatterySoc(double soc);
  void injectFault(const FaultData& fault);
  /** @brief Invoke on_control_lost from the SDK thread, like the vendor does. */
  void injectControlLost();

  Pose pose() const;
  double yaw() const;
  std::vector<MoveCall> moveCalls() const;
  int stopCallCount() const;
  std::vector<std::string> calls() const;
  void clearCalls();
  bool loopbackOpen() const;

private:
  void emitRobotStateLocked();
  SdkResult setMotionStatusResult(MotionStatus status);
  void startTicker();
  void stopTicker();
  void sendLoopback(const McData& sample);

  MockOptions options_;
  mutable std::mutex mutex_;
  SdkCallbacks callbacks_;
  std::vector<std::string> calls_;
  std::vector<MoveCall> move_calls_;
  int stop_calls_ = 0;

  Pose pose_;
  double yaw_ = 0.0;
  double cmd_vx_ = 0.0;
  double cmd_vy_ = 0.0;
  double cmd_yaw_rate_ = 0.0;
  RobotState state_;
  int64_t stamp_ns_ = 1000000000LL;  // synthetic, monotonic
  uint32_t seq_ = 0;
  int tick_count_ = 0;

  std::atomic<bool> connected_{false};
  std::atomic<bool> has_control_{false};
  std::atomic<bool> running_{false};
  std::thread ticker_;
  int loopback_fd_ = -1;
};

}  // namespace l2w_ros_control

#endif  // L2W_ROS_CONTROL_L2W_MOCK_SDK_HPP
