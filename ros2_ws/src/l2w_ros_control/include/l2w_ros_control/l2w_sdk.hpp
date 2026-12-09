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
 * @file l2w_sdk.hpp
 * @brief Seam over `robot_sdk::SDKClient`.
 *
 * The vendor SDK is not shipped with this repository and its licence terms are
 * undocumented, so this header defines the only surface the bridge knows: the
 * documented call names (Connect/Disconnect, TakeControl/ReleaseControl,
 * MoveVelocity, SoftEmergencyStop, postures, data callbacks, SetMcConfig).
 *
 * `makeVendorL2Sdk()` is compiled only when L2W_WITH_VENDOR_SDK=ON and both the
 * vendor headers and library are found; until then it returns nullptr and the
 * node reports `valid=false` instead of inventing an adapter.
 *
 * Threading contract (roadmap §3.0.1): the vendor docs forbid blocking the SDK
 * I/O thread from a callback, so callbacks may only copy data and set flags.
 * Every synchronous SDK call (Connect(..., true), Disconnect(true),
 * timeout_ms > 0) is made from the bridge's control thread, never from a
 * callback.
 */
#ifndef L2W_ROS_CONTROL_L2W_SDK_HPP
#define L2W_ROS_CONTROL_L2W_SDK_HPP

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "l2w_ros_control/l2w_types.hpp"

namespace l2w_ros_control
{

struct SdkConnection
{
  std::string host;           // vendor robot IP; empty means "use L2W_ROBOT_IP / config"
  uint16_t udp_port = 8082;   // documented default transport
  uint16_t ws_port = 8081;    // documented WebSocket port (unused by the UDP skeleton)
  int timeout_ms = 2000;
};

/**
 * @brief Callback set handed to the SDK.
 *
 * All callbacks run on the SDK/mock thread and must be non-blocking. The bridge
 * uses them only to copy the latest sample and to latch flags; the actual SDK
 * calls and zero-velocity dispatch happen in `L2Bridge::step()`.
 */
struct SdkCallbacks
{
  std::function<void(const McData&)> on_mc;
  std::function<void(const RobotState&)> on_robot_state;
  std::function<void(const FaultData&)> on_fault;
  std::function<void()> on_control_lost;
  std::function<void(SdkResult)> on_link;  // link up/down notifications
};

class L2Sdk
{
public:
  virtual ~L2Sdk() = default;

  virtual SdkResult connect(const SdkConnection& connection, const SdkCallbacks& callbacks,
                            int timeout_ms) = 0;
  virtual void disconnect(bool blocking) = 0;

  virtual SdkResult takeControl(int timeout_ms) = 0;
  virtual SdkResult releaseControl(int timeout_ms) = 0;

  virtual SdkResult setMcConfig(bool enable, int rate_hz) = 0;
  virtual SdkResult moveVelocity(double vx, double vy, double yaw_rate, int timeout_ms) = 0;
  virtual SdkResult softEmergencyStop(int timeout_ms) = 0;
  virtual SdkResult standUp(int timeout_ms) = 0;
  virtual SdkResult balanceStandUp(int timeout_ms) = 0;
  virtual SdkResult setMotionMode(MotionMode mode, int timeout_ms) = 0;

  virtual bool connected() const = 0;
  virtual bool hasControl() const = 0;
  virtual DeviceType deviceType() const = 0;

  /** @brief True when backed by the real vendor SDK, false for the loopback mock. */
  virtual bool vendorBacked() const = 0;
};

/** @brief True when the vendor adapter was compiled in (L2W_WITH_VENDOR_SDK). */
bool vendorSdkCompiled();

/**
 * @brief Production adapter. Returns nullptr unless the vendor SDK was compiled in.
 *
 * Blocked on: vendor headers/library and licence/access terms. See
 * src/vendor/README.md for the mapping the adapter must implement.
 */
std::unique_ptr<L2Sdk> makeVendorL2Sdk();

}  // namespace l2w_ros_control

#endif  // L2W_ROS_CONTROL_L2W_SDK_HPP
