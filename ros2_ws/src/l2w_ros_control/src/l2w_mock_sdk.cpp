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

#include "l2w_ros_control/l2w_mock_sdk.hpp"

#include <chrono>
#include <cmath>
#include <utility>

#include "l2w_ros_control/l2w_protocol.hpp"

#if defined(__unix__) || defined(__APPLE__)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#define L2W_HAVE_POSIX_SOCKETS 1
#else
#define L2W_HAVE_POSIX_SOCKETS 0
#endif

namespace l2w_ros_control
{

MockL2Sdk::MockL2Sdk(const MockOptions& options) : options_(options)
{
  pose_.position.x = options_.initial_x;
  pose_.position.y = options_.initial_y;
  yaw_ = options_.initial_yaw;
  pose_.orientation = quaternionFromYaw(yaw_);

  // Start at wall-clock time so mock odometry/TF stamps look plausible in ROS
  // tools; each tick advances the stamp by the integrated dt.
  stamp_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                  std::chrono::system_clock::now().time_since_epoch())
                  .count();

  state_.battery_soc = 0.80;
  state_.motion_status = MotionStatus::StandUp;
  state_.control_source = ControlSource::Sdk;
  state_.joint_names = {"fl_hip", "fr_hip", "rl_hip", "rr_hip"};
  state_.joint_temperatures_c = {31.0, 32.0, 30.5, 31.5};
  state_.valid = true;
}

MockL2Sdk::~MockL2Sdk()
{
  stopTicker();
  if (loopback_fd_ >= 0)
  {
#if L2W_HAVE_POSIX_SOCKETS
    ::close(loopback_fd_);
#endif
    loopback_fd_ = -1;
  }
}

SdkResult MockL2Sdk::connect(const SdkConnection& /*connection*/, const SdkCallbacks& callbacks,
                             int /*timeout_ms*/)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    callbacks_ = callbacks;
    calls_.push_back("connect");
  }
  if (options_.loopback && options_.loopback_port > 0)
  {
#if L2W_HAVE_POSIX_SOCKETS
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
    {
      return SdkResult::NotAvailable;
    }
    loopback_fd_ = fd;
#else
    return SdkResult::NotAvailable;
#endif
  }
  connected_.store(true);
  if (callbacks.on_link)
  {
    callbacks.on_link(SdkResult::Ok);
  }
  if (options_.auto_tick)
  {
    startTicker();
  }
  return SdkResult::Ok;
}

void MockL2Sdk::disconnect(bool /*blocking*/)
{
  stopTicker();
  connected_.store(false);
  has_control_.store(false);
  std::lock_guard<std::mutex> lock(mutex_);
  calls_.push_back("disconnect");
}

SdkResult MockL2Sdk::takeControl(int /*timeout_ms*/)
{
  if (!connected_.load())
  {
    return SdkResult::NotConnected;
  }
  has_control_.store(true);
  std::lock_guard<std::mutex> lock(mutex_);
  calls_.push_back("take_control");
  return SdkResult::Ok;
}

SdkResult MockL2Sdk::releaseControl(int /*timeout_ms*/)
{
  has_control_.store(false);
  std::lock_guard<std::mutex> lock(mutex_);
  calls_.push_back("release_control");
  return SdkResult::Ok;
}

SdkResult MockL2Sdk::setMcConfig(bool /*enable*/, int /*rate_hz*/)
{
  std::lock_guard<std::mutex> lock(mutex_);
  calls_.push_back("set_mc_config");
  return connected_.load() ? SdkResult::Ok : SdkResult::NotConnected;
}

SdkResult MockL2Sdk::moveVelocity(double vx, double vy, double yaw_rate, int /*timeout_ms*/)
{
  if (!connected_.load())
  {
    return SdkResult::NotConnected;
  }
  if (!has_control_.load())
  {
    return SdkResult::NotControlled;
  }
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(yaw_rate))
  {
    return SdkResult::InvalidArgument;  // vendor: NaN/inf -> std::errc::invalid_argument
  }
  std::lock_guard<std::mutex> lock(mutex_);
  cmd_vx_ = vx;
  cmd_vy_ = vy;
  cmd_yaw_rate_ = yaw_rate;
  move_calls_.push_back(MoveCall{vx, vy, yaw_rate});
  if (vx == 0.0 && vy == 0.0 && yaw_rate == 0.0)
  {
    ++stop_calls_;
  }
  return SdkResult::Ok;
}

SdkResult MockL2Sdk::softEmergencyStop(int /*timeout_ms*/)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.software_emergency_stop = true;
    state_.motion_status = MotionStatus::EmergencyStop;
    cmd_vx_ = cmd_vy_ = cmd_yaw_rate_ = 0.0;
    calls_.push_back("soft_emergency_stop");
  }
  emitRobotStateLocked();
  return SdkResult::Ok;
}

SdkResult MockL2Sdk::standUp(int /*timeout_ms*/)
{
  if (!has_control_.load())
  {
    return SdkResult::NotControlled;
  }
  // Mock-only: a real StandUp is followed by MOTION_STATUS_WALK, so jump there.
  return setMotionStatusResult(MotionStatus::Walk);
}

SdkResult MockL2Sdk::balanceStandUp(int /*timeout_ms*/)
{
  if (!has_control_.load())
  {
    return SdkResult::NotControlled;
  }
  return setMotionStatusResult(MotionStatus::BalanceStand);
}

SdkResult MockL2Sdk::setMotionMode(MotionMode mode, int /*timeout_ms*/)
{
  const SdkResult checked = checkMotionMode(mode);
  if (checked != SdkResult::Ok)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    calls_.push_back("set_motion_mode:" + toString(mode));
    return checked;
  }
  if (!has_control_.load())
  {
    return SdkResult::NotControlled;
  }
  MotionStatus status = MotionStatus::Walk;
  switch (mode)
  {
    case MotionMode::Walk:
      status = MotionStatus::Walk;
      break;
    case MotionMode::BalanceStand:
      status = MotionStatus::BalanceStand;
      break;
    case MotionMode::Stair:
      status = MotionStatus::Stair;
      break;
    case MotionMode::Crawl:
      status = MotionStatus::Crawl;
      break;
    case MotionMode::CrawlWalk:
      status = MotionStatus::CrawlWalk;
      break;
    case MotionMode::PosControl:
      status = MotionStatus::PosControl;
      break;
    case MotionMode::Locked:
      status = MotionStatus::Locked;
      break;
    default:
      return SdkResult::UnsupportedDeviceOperation;
  }
  return setMotionStatusResult(status);
}

void MockL2Sdk::tick(double dt)
{
  if (dt <= 0.0)
  {
    return;
  }
  McData sample;
  RobotState state_copy;
  bool emit_state = false;
  SdkCallbacks callbacks;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double world_vx = std::cos(yaw_) * cmd_vx_ - std::sin(yaw_) * cmd_vy_;
    const double world_vy = std::sin(yaw_) * cmd_vx_ + std::cos(yaw_) * cmd_vy_;

    pose_.position.x += world_vx * dt;
    pose_.position.y += world_vy * dt;
    yaw_ += cmd_yaw_rate_ * dt;
    pose_.orientation = quaternionFromYaw(yaw_);

    stamp_ns_ += static_cast<int64_t>(dt * 1e9);

    sample.stamp_ns = stamp_ns_;
    sample.pose = pose_;
    sample.world_velocity = Vector3d{world_vx, world_vy, 0.0};
    sample.world_angular_velocity = Vector3d{0.0, 0.0, cmd_yaw_rate_};
    sample.body_velocity = Vector3d{cmd_vx_, cmd_vy_, 0.0};
    sample.body_angular_velocity = Vector3d{0.0, 0.0, cmd_yaw_rate_};
    sample.valid = true;

    ++tick_count_;
    emit_state = (tick_count_ % 10) == 0;
    if (emit_state)
    {
      state_.stamp_ns = stamp_ns_;
      state_.valid = true;
      state_copy = state_;
    }
    callbacks = callbacks_;
    ++seq_;
  }

  sendLoopback(sample);
  if (callbacks.on_mc)
  {
    callbacks.on_mc(sample);
  }
  if (emit_state && callbacks.on_robot_state)
  {
    callbacks.on_robot_state(state_copy);
  }
}

void MockL2Sdk::setMotionStatus(MotionStatus status)
{
  setMotionStatusResult(status);
}

SdkResult MockL2Sdk::setMotionStatusResult(MotionStatus status)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.motion_status = status;
    state_.valid = true;
  }
  emitRobotStateLocked();
  return SdkResult::Ok;
}

void MockL2Sdk::setSoftwareEmergencyStop(bool active)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.software_emergency_stop = active;
    if (active)
    {
      state_.motion_status = MotionStatus::EmergencyStop;
      cmd_vx_ = cmd_vy_ = cmd_yaw_rate_ = 0.0;
    }
  }
  emitRobotStateLocked();
}

void MockL2Sdk::setBatterySoc(double soc)
{
  std::lock_guard<std::mutex> lock(mutex_);
  state_.battery_soc = soc;
}

void MockL2Sdk::injectFault(const FaultData& fault)
{
  SdkCallbacks callbacks;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    callbacks = callbacks_;
  }
  if (callbacks.on_fault)
  {
    callbacks.on_fault(fault);
  }
}

void MockL2Sdk::injectControlLost()
{
  SdkCallbacks callbacks;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    calls_.push_back("control_lost");
    callbacks = callbacks_;
  }
  if (callbacks.on_control_lost)
  {
    callbacks.on_control_lost();
  }
}

void MockL2Sdk::emitRobotStateLocked()
{
  RobotState copy;
  SdkCallbacks callbacks;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.stamp_ns = stamp_ns_;
    copy = state_;
    callbacks = callbacks_;
  }
  if (callbacks.on_robot_state)
  {
    callbacks.on_robot_state(copy);
  }
}

Pose MockL2Sdk::pose() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pose_;
}

double MockL2Sdk::yaw() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return yaw_;
}

std::vector<MoveCall> MockL2Sdk::moveCalls() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return move_calls_;
}

int MockL2Sdk::stopCallCount() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stop_calls_;
}

std::vector<std::string> MockL2Sdk::calls() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return calls_;
}

void MockL2Sdk::clearCalls()
{
  std::lock_guard<std::mutex> lock(mutex_);
  calls_.clear();
  move_calls_.clear();
  stop_calls_ = 0;
}

bool MockL2Sdk::loopbackOpen() const
{
  return loopback_fd_ >= 0;
}

void MockL2Sdk::startTicker()
{
  if (running_.exchange(true))
  {
    return;
  }
  const double rate = options_.mc_rate_hz > 0.0 ? options_.mc_rate_hz : 50.0;
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / rate));
  ticker_ = std::thread([this, period]() {
    auto next = std::chrono::steady_clock::now();
    while (running_.load())
    {
      next += period;
      tick(1.0 / (options_.mc_rate_hz > 0.0 ? options_.mc_rate_hz : 50.0));
      std::this_thread::sleep_until(next);
    }
  });
}

void MockL2Sdk::stopTicker()
{
  if (!running_.exchange(false))
  {
    if (ticker_.joinable())
    {
      ticker_.join();
    }
    return;
  }
  if (ticker_.joinable())
  {
    ticker_.join();
  }
}

void MockL2Sdk::sendLoopback(const McData& sample)
{
  const int fd = loopback_fd_;
  if (fd < 0)
  {
    return;
  }
#if L2W_HAVE_POSIX_SOCKETS
  const std::vector<uint8_t> payload = encodeMcData(sample);
  uint32_t seq = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    seq = seq_;
  }
  const std::vector<uint8_t> frame = encodeFrame(FrameType::McData, seq, payload.data(), payload.size());
  if (frame.empty())
  {
    return;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(options_.loopback_port);
  if (::inet_pton(AF_INET, options_.loopback_host.c_str(), &addr.sin_addr) != 1)
  {
    return;
  }
  ::sendto(fd, frame.data(), frame.size(), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
#else
  (void)sample;
#endif
}

}  // namespace l2w_ros_control
