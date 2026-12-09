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

#include "l2w_ros_control/l2w_bridge.hpp"

#include <cmath>
#include <utility>

namespace l2w_ros_control
{
namespace
{

constexpr double kEpsilon = 1e-9;

double clampValue(double value, double limit)
{
  if (value > limit)
  {
    return limit;
  }
  if (value < -limit)
  {
    return -limit;
  }
  return value;
}

std::chrono::steady_clock::duration secondsToDuration(double seconds)
{
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));
}

}  // namespace

L2Bridge::L2Bridge(std::unique_ptr<L2Sdk> sdk, BridgeConfig config, BridgeOutput* output,
                   SteadyNowFn now_fn)
    : sdk_(std::move(sdk)), config_(config), output_(output), now_fn_(std::move(now_fn))
{
  status_.vendor_backed = sdk_ != nullptr && sdk_->vendorBacked();
  status_.device_type = sdk_ != nullptr ? sdk_->deviceType() : DeviceType::Unknown;
}

L2Bridge::~L2Bridge()
{
  shutdown();
}

bool L2Bridge::init()
{
  BridgeStatus st = status();
  if (!sdk_)
  {
    st.last_result = SdkResult::NotAvailable;
    st.last_reason = "backend_unavailable";
    commitStatus(st);
    return false;
  }

  SdkCallbacks callbacks;
  callbacks.on_mc = [this](const McData& sample) { onMcData(sample); };
  callbacks.on_robot_state = [this](const RobotState& state) { onRobotState(state); };
  callbacks.on_fault = [this](const FaultData& fault) { onFault(fault); };
  callbacks.on_control_lost = [this]() { onControlLost(); };

  const SdkResult connect_result =
      sdk_->connect(config_.connection, callbacks, config_.sdk_timeout_ms);
  st.last_result = connect_result;
  st.connected = (connect_result == SdkResult::Ok);
  st.vendor_backed = sdk_->vendorBacked();
  st.device_type = sdk_->deviceType();
  if (!st.connected)
  {
    st.last_reason = "connect_failed";
    commitStatus(st);
    return false;
  }

  if (config_.require_control)
  {
    const SdkResult control_result = sdk_->takeControl(config_.sdk_timeout_ms);
    st.has_control = (control_result == SdkResult::Ok);
    st.last_result = control_result;
  }
  const SdkResult mc_result = sdk_->setMcConfig(true, config_.mc_rate_hz);
  if (st.last_result == SdkResult::Ok)
  {
    st.last_result = mc_result;
  }

  st.last_reason = (st.has_control || !config_.require_control) ? "ready" : "no_control";
  initialized_ = true;
  commitStatus(st);
  return st.connected && (!config_.require_control || st.has_control);
}

void L2Bridge::setCommand(double vx, double vy, double yaw_rate)
{
  std::lock_guard<std::mutex> lock(cmd_mutex_);
  cmd_vx_ = vx;
  cmd_vy_ = vy;
  cmd_yaw_rate_ = yaw_rate;
  last_cmd_ = now_fn_();
  has_cmd_ = true;
}

void L2Bridge::step()
{
  if (!initialized_ || shut_down_)
  {
    return;
  }

  const auto now = now_fn_();
  BridgeStatus st = status();
  RobotState rs;
  FaultData fault;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    rs = robot_state_;
    fault = last_fault_;
  }

  // --- Odometry / state mirroring ---------------------------------------
  bool stale = true;
  bool new_sample = false;
  McData sample;
  {
    std::lock_guard<std::mutex> lock(mc_mutex_);
    stale = !have_mc_ || (now - mc_arrival_) > secondsToDuration(config_.state_timeout);
    if (!stale && mc_.stamp_ns != last_published_stamp_)
    {
      sample = mc_;
      new_sample = true;
    }
  }
  if (new_sample && output_ != nullptr)
  {
    OdometrySample odometry;
    odometry.stamp_ns = sample.stamp_ns;
    odometry.pose = sample.pose;
    odometry.body_velocity = sample.body_velocity;
    odometry.body_angular_velocity = sample.body_angular_velocity;
    odometry.world_velocity = sample.world_velocity;
    odometry.anchored = false;
    output_->publishOdometry(odometry);
    last_published_stamp_ = sample.stamp_ns;
    ++st.odometry_samples;
  }
  if (rs.valid && rs.stamp_ns != last_state_stamp_ && output_ != nullptr)
  {
    output_->publishRobotState(rs);
    last_state_stamp_ = rs.stamp_ns;
  }

  st.connected = sdk_ != nullptr && sdk_->connected();
  st.has_control = sdk_ != nullptr && sdk_->hasControl();
  st.vendor_backed = sdk_ != nullptr && sdk_->vendorBacked();
  st.mc_stale = stale;
  st.odom_anchored = false;
  st.estop = rs.software_emergency_stop;
  st.motion_status = rs.motion_status;
  st.control_source = rs.control_source;
  st.battery_soc = rs.battery_soc;
  st.fault_level = fault.level;
  st.fault_blocking = fault_blocking_.load();

  do
  {
    if (!st.connected)
    {
      st.motion_enabled = false;
      st.last_reason = "not_connected";
      st.last_result = SdkResult::NotConnected;
      break;
    }

    if (config_.require_control && !st.has_control)
    {
      ensureControl(now, st);
      st.has_control = sdk_->hasControl();
      if (!st.has_control)
      {
        st.motion_enabled = false;
        st.last_reason = "not_controlled";
        break;
      }
    }

    // Callback-latched conditions. The callbacks themselves never call the SDK.
    // The control-lost latch survives until a zero command is actually sent, so
    // a loss immediately followed by re-acquisition still stops once.
    if (control_lost_.load())
    {
      const bool can_stop = sdk_->connected() && sdk_->hasControl();
      sendZero("control_lost", st);
      if (can_stop)
      {
        control_lost_.store(false);
      }
      break;
    }
    if (fault_blocking_.load())
    {
      sendZero("fault_blocking", st);
      break;
    }
    if (st.estop)
    {
      sendZero("software_estop", st);
      break;
    }
    if (stale)
    {
      sendZero("mc_stale", st);
      break;
    }

    if (!driveablePosture())
    {
      if (config_.auto_stand && !stand_requested_)
      {
        stand_requested_ = true;
        setResult(sdk_->standUp(config_.sdk_timeout_ms), st);
        sendZero("standing_up", st);
        break;
      }
      sendZero("posture_not_ready", st);
      break;
    }

    double vx = 0.0;
    double vy = 0.0;
    double yaw_rate = 0.0;
    bool timed_out = false;
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      timed_out = !has_cmd_ || (now - last_cmd_) > secondsToDuration(config_.cmd_vel_timeout);
      vx = cmd_vx_;
      vy = cmd_vy_;
      yaw_rate = cmd_yaw_rate_;
    }
    if (timed_out)
    {
      sendZero("cmd_timeout", st);
      break;
    }

    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(yaw_rate))
    {
      // Documented MoveVelocity contract: NaN/inf is invalid, never forwarded.
      sendZero("invalid_command", st);
      break;
    }

    vx = clampValue(vx, config_.max_linear_vel);
    vy = clampValue(vy, config_.max_linear_vel);
    yaw_rate = clampValue(yaw_rate, config_.max_angular_vel);

    if (std::fabs(vx) < kEpsilon && std::fabs(vy) < kEpsilon && std::fabs(yaw_rate) < kEpsilon)
    {
      sendZero("cmd_zero", st);
      break;
    }

    // The vendor documents continuous MoveVelocity at 10-20 Hz. The control
    // loop may run faster; hold the last command instead of flooding the SDK.
    if (config_.move_rate_hz > 0.0 && have_move_sent_ &&
        (now - last_move_sent_) < secondsToDuration(1.0 / config_.move_rate_hz))
    {
      st.motion_enabled = true;
      st.last_reason = "move_hold";
      break;
    }

    const SdkResult result = sdk_->moveVelocity(vx, vy, yaw_rate, config_.sdk_timeout_ms);
    setResult(result, st);
    ++st.move_commands;
    st.motion_enabled = (result == SdkResult::Ok);
    st.last_reason = st.motion_enabled ? "move" : "move_failed";
    if (st.motion_enabled)
    {
      have_move_sent_ = true;
      last_move_sent_ = now;
    }
  } while (false);

  commitStatus(st);
}

void L2Bridge::shutdown()
{
  if (shut_down_)
  {
    return;
  }
  BridgeStatus st = status();
  if (sdk_ != nullptr && sdk_->connected())
  {
    if (sdk_->hasControl())
    {
      if (sdk_->moveVelocity(0.0, 0.0, 0.0, config_.sdk_timeout_ms) == SdkResult::Ok)
      {
        ++st.zero_commands;
      }
      sdk_->releaseControl(config_.sdk_timeout_ms);
    }
    sdk_->disconnect(true);
  }
  st.motion_enabled = false;
  st.connected = false;
  st.has_control = false;
  st.last_reason = "shutdown";
  shut_down_ = true;
  commitStatus(st);
}

bool L2Bridge::driveablePosture() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  switch (robot_state_.motion_status)
  {
    case MotionStatus::Walk:
    case MotionStatus::Stair:
    case MotionStatus::Crawl:
    case MotionStatus::CrawlWalk:
    case MotionStatus::Gait:
      return true;
    default:
      return false;
  }
}

void L2Bridge::ensureControl(std::chrono::steady_clock::time_point now, BridgeStatus& status)
{
  if (now - last_control_attempt_ < std::chrono::seconds(2))
  {
    return;
  }
  last_control_attempt_ = now;
  const SdkResult result = sdk_->takeControl(config_.sdk_timeout_ms);
  status.has_control = (result == SdkResult::Ok);
  setResult(result, status);
}

SdkResult L2Bridge::sendZero(const char* reason, BridgeStatus& status)
{
  SdkResult result = SdkResult::NotControlled;
  if (sdk_ != nullptr && sdk_->connected() && sdk_->hasControl())
  {
    result = sdk_->moveVelocity(0.0, 0.0, 0.0, config_.sdk_timeout_ms);
    ++status.zero_commands;
  }
  have_move_sent_ = false;
  status.motion_enabled = false;
  status.last_reason = reason;
  setResult(result, status);
  return result;
}

void L2Bridge::setResult(SdkResult result, BridgeStatus& status)
{
  status.last_result = result;
}

void L2Bridge::commitStatus(BridgeStatus status)
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_ = std::move(status);
}

void L2Bridge::onMcData(const McData& sample)
{
  std::lock_guard<std::mutex> lock(mc_mutex_);
  mc_ = sample;
  have_mc_ = true;
  mc_arrival_ = now_fn_();
}

void L2Bridge::onRobotState(const RobotState& state)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  robot_state_ = state;
}

void L2Bridge::onFault(const FaultData& fault)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  last_fault_ = fault;
  fault_blocking_.store(fault.blocksMotion());
}

void L2Bridge::onControlLost()
{
  control_lost_.store(true);
}

}  // namespace l2w_ros_control
