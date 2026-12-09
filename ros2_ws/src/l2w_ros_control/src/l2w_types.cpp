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

#include "l2w_ros_control/l2w_types.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace l2w_ros_control
{

bool isUnsupportedMotionMode(MotionMode mode, DeviceType type)
{
  switch (mode)
  {
    case MotionMode::Climb:
    case MotionMode::Slim:
    case MotionMode::SkWalk:
    case MotionMode::Sand:
      return true;
    case MotionMode::Gait:
      // Documented for wheeled L2-W / L2-W Ultra only. Before handshake the
      // device type is UNKNOWN, so do not claim the capability.
      return type != DeviceType::L2 && type != DeviceType::L2Ultra;
    default:
      return false;
  }
}

SdkResult checkMotionMode(MotionMode mode, DeviceType type)
{
  return isUnsupportedMotionMode(mode, type) ? SdkResult::UnsupportedDeviceOperation
                                             : SdkResult::Ok;
}

std::string toString(DeviceType type)
{
  switch (type)
  {
    case DeviceType::L2:
      return "L2";
    case DeviceType::L2F:
      return "L2F";
    case DeviceType::L2Ultra:
      return "L2_ULTRA";
    default:
      return "UNKNOWN";
  }
}

std::string toString(SdkResult result)
{
  switch (result)
  {
    case SdkResult::Ok:
      return "ok";
    case SdkResult::Timeout:
      return "timeout";
    case SdkResult::NotConnected:
      return "not_connected";
    case SdkResult::NotControlled:
      return "not_controlled";
    case SdkResult::UnsupportedDeviceOperation:
      return "unsupported_device_operation";
    case SdkResult::Fault:
      return "fault";
    case SdkResult::NotAvailable:
      return "not_available";
    case SdkResult::InvalidArgument:
      return "invalid_argument";
    case SdkResult::OperationInProgress:
      return "operation_in_progress";
    case SdkResult::ShakeHandFailed:
      return "shake_hand_failed";
    case SdkResult::ProtocolMismatch:
      return "protocol_mismatch";
    case SdkResult::ControlledDenial:
      return "controlled_denial";
    case SdkResult::ConnectFailed:
      return "connect_failed";
    default:
      return "unknown";
  }
}

std::string toString(MotionStatus status)
{
  switch (status)
  {
    case MotionStatus::Damping:
      return "damping";
    case MotionStatus::StandUp:
      return "stand_up";
    case MotionStatus::Walk:
      return "walk";
    case MotionStatus::BalanceStand:
      return "balance_stand";
    case MotionStatus::Stair:
      return "stair";
    case MotionStatus::Crawl:
      return "crawl";
    case MotionStatus::CrawlWalk:
      return "crawl_walk";
    case MotionStatus::PosControl:
      return "pos_control";
    case MotionStatus::Locked:
      return "locked";
    case MotionStatus::Sitting:
      return "sitting";
    case MotionStatus::EmergencyStop:
      return "emergency_stop";
    case MotionStatus::Gait:
      return "gait";
    case MotionStatus::Climb:
      return "climb";
    case MotionStatus::LieDown:
      return "lie_down";
    default:
      return "unknown";
  }
}

std::string toString(ControlSource source)
{
  switch (source)
  {
    case ControlSource::App:
      return "app";
    case ControlSource::RemoteController:
      return "remote_controller";
    case ControlSource::Sdk:
      return "sdk";
    case ControlSource::Autonomous:
      return "autonomous";
    default:
      return "unknown";
  }
}

std::string toString(FaultLevel level)
{
  switch (level)
  {
    case FaultLevel::Warning:
      return "warning";
    case FaultLevel::Error:
      return "error";
    case FaultLevel::FatalError:
      return "fatal_error";
    default:
      return "none";
  }
}

std::string toString(MotionMode mode)
{
  switch (mode)
  {
    case MotionMode::Walk:
      return "walk";
    case MotionMode::BalanceStand:
      return "balance_stand";
    case MotionMode::Stair:
      return "stair";
    case MotionMode::Crawl:
      return "crawl";
    case MotionMode::CrawlWalk:
      return "crawl_walk";
    case MotionMode::PosControl:
      return "pos_control";
    case MotionMode::Locked:
      return "locked";
    case MotionMode::Climb:
      return "climb";
    case MotionMode::Slim:
      return "slim";
    case MotionMode::SkWalk:
      return "sk_walk";
    case MotionMode::Sand:
      return "sand";
    case MotionMode::Gait:
      return "gait";
    default:
      return "unknown";
  }
}

DeviceType parseDeviceType(const std::string& text)
{
  std::string lowered;
  lowered.reserve(text.size());
  for (char c : text)
  {
    if (c == '-' || c == ' ')
    {
      lowered.push_back('_');
    }
    else
    {
      lowered.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
  }
  if (lowered == "l2" || lowered == "l2_w" || lowered == "l2w")
  {
    return DeviceType::L2;
  }
  if (lowered == "l2f")
  {
    return DeviceType::L2F;
  }
  if (lowered == "l2_ultra" || lowered == "l2ultra")
  {
    return DeviceType::L2Ultra;
  }
  return DeviceType::Unknown;
}

Quaternion quaternionFromYaw(double yaw)
{
  Quaternion q;
  q.w = std::cos(yaw * 0.5);
  q.z = std::sin(yaw * 0.5);
  return q;
}

double yawFromQuaternion(const Quaternion& q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace l2w_ros_control
