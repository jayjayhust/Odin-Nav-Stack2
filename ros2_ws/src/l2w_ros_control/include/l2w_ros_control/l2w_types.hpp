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
 * @file l2w_types.hpp
 * @brief Transport-agnostic data model of the 钢镚 L2-W (Genisom AI) body.
 *
 * Every field here is taken from the vendor's published SDK surface
 * (docs/ROADMAP.md §3.0 and the 2026-12-09 L2 developer docs): `DeviceType`
 * L2/L2F/L2_ULTRA, `OnMcData` carrying a w-x-y-z quaternion, world position,
 * world/body linear and angular velocity and a nanosecond stamp, and
 * `RobotState` carrying battery, motion status, joint temperatures and control
 * source. Nothing in this file is a measured value; see docs/l2w_bringup.md for
 * the documented fields and the still-undocumented wire format.
 */
#ifndef L2W_ROS_CONTROL_L2W_TYPES_HPP
#define L2W_ROS_CONTROL_L2W_TYPES_HPP

#include <cstdint>
#include <string>
#include <vector>

namespace l2w_ros_control
{

/** @brief `DeviceType` enumerated by the vendor SDK. Base L2-W is expected to report L2. */
enum class DeviceType : int
{
  Unknown = 0,
  L2 = 1,
  L2F = 2,
  L2Ultra = 3,
};

/**
 * @brief Result of one SDK call. Values are ONS2-internal; the vendor adapter
 * maps the documented `std::error_code` values onto these categories.
 */
enum class SdkResult : int
{
  Ok = 0,
  Timeout = 1,
  NotConnected = 2,
  NotControlled = 3,
  UnsupportedDeviceOperation = 4,
  Fault = 5,
  NotAvailable = 6,  // vendor SDK not compiled / not reachable
  InvalidArgument = 7,
  OperationInProgress = 8,  // same operation already running
  ShakeHandFailed = 9,
  ProtocolMismatch = 10,
  ControlledDenial = 11,
  ConnectFailed = 12,
};

/**
 * @brief `MOTION_STATUS_*` values named in the vendor docs.
 *
 * `Walk` is the documented "standing completed, can move" state; `StandUp` is
 * the transition. `Gait` is the wheeled-device precision gait. `Damping`,
 * `Sitting` and `EmergencyStop` are ONS2-internal convenience states.
 */
enum class MotionStatus : int
{
  Unknown = 0,
  Damping = 1,
  StandUp = 2,
  Walk = 3,
  BalanceStand = 4,
  Stair = 5,
  Crawl = 6,
  CrawlWalk = 7,
  PosControl = 8,
  Locked = 9,
  Sitting = 10,
  EmergencyStop = 11,
  Gait = 12,
  Climb = 13,
  LieDown = 14,
};

enum class ControlSource : int
{
  Unknown = 0,
  App = 1,
  RemoteController = 2,
  Sdk = 3,
  Autonomous = 4,
};

enum class FaultLevel : int
{
  None = 0,
  Warning = 1,
  Error = 2,
  FatalError = 3,
};

struct Quaternion
{
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct Vector3d
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct Pose
{
  Vector3d position;
  Quaternion orientation;
};

/**
 * @brief One `OnMcData` sample.
 *
 * `pose` is the vendor world frame. The vendor docs define no map anchor and
 * no covariance, so this is dead reckoning only: it must never overwrite the
 * `map` pose owned by Odin1 MindSLAM.
 */
struct McData
{
  int64_t stamp_ns = 0;  // vendor nanosecond stamp; epoch not documented
  Pose pose;
  Vector3d world_velocity;          // [m/s] vendor `v_world`
  Vector3d world_angular_velocity;  // [rad/s] vendor `omega_world`
  Vector3d body_velocity;           // [m/s] vendor `v_body`
  Vector3d body_angular_velocity;   // [rad/s] vendor `omega_body`
  bool valid = false;
};

/** @brief Mirror of the fields `RobotState` exposes to the operator console. */
struct RobotState
{
  int64_t stamp_ns = 0;
  double battery_soc = -1.0;  // [0, 1]; negative = not reported
  MotionStatus motion_status = MotionStatus::Unknown;
  ControlSource control_source = ControlSource::Unknown;
  bool software_emergency_stop = false;
  // Joint arrays are matched by name, never by fixed index (roadmap §3.0.4).
  std::vector<std::string> joint_names;
  std::vector<double> joint_temperatures_c;
  bool valid = false;
};

struct FaultData
{
  FaultLevel level = FaultLevel::None;
  uint32_t code = 0;
  std::string message;

  /** @brief Roadmap §3.0.1: Error/FatalError stop motion and zero velocity. */
  bool blocksMotion() const
  {
    return level == FaultLevel::Error || level == FaultLevel::FatalError;
  }
};

/**
 * @brief Motion modes a profile may request.
 *
 * Supported on all L2 types: Walk, BalanceStand, Stair, Crawl, CrawlWalk,
 * PosControl, Locked. Documented unsupported on all L2 types: Climb, Slim,
 * SkWalk, Sand. `Gait` is supported only on wheeled device types (L2-W and
 * L2-W Ultra) and rejected on the point-foot L2F. None of the unsupported modes
 * may appear in a shipped profile.
 */
enum class MotionMode : int
{
  Walk = 0,
  BalanceStand = 1,
  Stair = 2,
  Crawl = 3,
  CrawlWalk = 4,
  PosControl = 5,
  Locked = 6,
  Climb = 7,
  Slim = 8,
  SkWalk = 9,
  Sand = 10,
  Gait = 11,
};

/** @brief `type` matters only for `Gait`; defaults to the wheeled L2-W. */
bool isUnsupportedMotionMode(MotionMode mode, DeviceType type = DeviceType::L2);

/** @brief Ok for a supported mode, UnsupportedDeviceOperation otherwise. */
SdkResult checkMotionMode(MotionMode mode, DeviceType type = DeviceType::L2);

std::string toString(DeviceType type);
std::string toString(SdkResult result);
std::string toString(MotionStatus status);
std::string toString(ControlSource source);
std::string toString(FaultLevel level);
std::string toString(MotionMode mode);

/** @brief Parse "L2", "L2F", "L2_ULTRA" (case-insensitive); Unknown otherwise. */
DeviceType parseDeviceType(const std::string& text);

/** @brief Yaw-only quaternion, used by the mock and by the kinematic checks. */
Quaternion quaternionFromYaw(double yaw);

/** @brief Extract yaw from a w-x-y-z quaternion; assumes a mostly planar attitude. */
double yawFromQuaternion(const Quaternion& q);

}  // namespace l2w_ros_control

#endif  // L2W_ROS_CONTROL_L2W_TYPES_HPP
