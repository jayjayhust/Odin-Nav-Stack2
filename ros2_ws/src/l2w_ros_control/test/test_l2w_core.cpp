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
 * @file test_l2w_core.cpp
 * @brief Loopback codec, mock SDK, control state machine and kinematic checks.
 *
 * Everything here runs without hardware and without ROS. The mock is synthetic;
 * these tests prove the wiring and the gating rules, not robot behaviour.
 */
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "l2w_ros_control/l2w_bridge.hpp"
#include "l2w_ros_control/l2w_mock_sdk.hpp"
#include "l2w_ros_control/l2w_protocol.hpp"

namespace l2w_ros_control
{
namespace
{

constexpr double kTol = 1e-9;

class FakeClock
{
public:
  std::chrono::steady_clock::time_point now() const
  {
    return std::chrono::steady_clock::time_point(std::chrono::seconds(1000)) + elapsed_;
  }

  void advance(double seconds)
  {
    elapsed_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(seconds));
  }

private:
  std::chrono::steady_clock::duration elapsed_{};
};

class RecordingOutput : public BridgeOutput
{
public:
  void publishOdometry(const OdometrySample& sample) override
  {
    odometry.push_back(sample);
  }
  void publishRobotState(const RobotState& state) override
  {
    states.push_back(state);
  }

  std::vector<OdometrySample> odometry;
  std::vector<RobotState> states;
};

bool hasCall(const std::vector<std::string>& calls, const std::string& name)
{
  for (const auto& call : calls)
  {
    if (call == name)
    {
      return true;
    }
  }
  return false;
}

int indexOfCall(const std::vector<std::string>& calls, const std::string& name)
{
  for (size_t i = 0; i < calls.size(); ++i)
  {
    if (calls[i] == name)
    {
      return static_cast<int>(i);
    }
  }
  return -1;
}

// --------------------------------------------------------------------------
// Frame codec
// --------------------------------------------------------------------------

TEST(L2wProtocol, McDataRoundTrip)
{
  McData sample;
  sample.stamp_ns = 1234567890123LL;
  sample.pose.position = Vector3d{1.5, -2.25, 0.125};
  sample.pose.orientation = quaternionFromYaw(0.75);
  sample.world_velocity = Vector3d{0.1, 0.2, 0.3};
  sample.world_angular_velocity = Vector3d{0.01, 0.02, 0.03};
  sample.body_velocity = Vector3d{-0.4, 0.5, 0.0};
  sample.body_angular_velocity = Vector3d{-0.05, 0.06, 0.07};
  sample.valid = true;

  const auto payload = encodeMcData(sample);
  const auto frame = encodeFrame(FrameType::McData, 42, payload.data(), payload.size());
  ASSERT_FALSE(frame.empty());

  FrameType type{};
  uint32_t seq = 0;
  std::vector<uint8_t> decoded_payload;
  std::string error;
  ASSERT_TRUE(decodeFrame(frame.data(), frame.size(), type, seq, decoded_payload, &error)) << error;
  EXPECT_EQ(type, FrameType::McData);
  EXPECT_EQ(seq, 42u);

  McData decoded;
  ASSERT_TRUE(decodeMcData(decoded_payload.data(), decoded_payload.size(), decoded, &error))
      << error;
  EXPECT_EQ(decoded.stamp_ns, sample.stamp_ns);
  EXPECT_DOUBLE_EQ(decoded.pose.position.x, 1.5);
  EXPECT_DOUBLE_EQ(decoded.pose.position.y, -2.25);
  EXPECT_DOUBLE_EQ(decoded.pose.orientation.z, sample.pose.orientation.z);
  EXPECT_DOUBLE_EQ(decoded.world_angular_velocity.z, 0.03);
  EXPECT_DOUBLE_EQ(decoded.body_velocity.x, -0.4);
  EXPECT_DOUBLE_EQ(decoded.body_angular_velocity.z, 0.07);
  EXPECT_TRUE(decoded.valid);
}

TEST(L2wProtocol, RobotStateRoundTripPreservesJointNames)
{
  RobotState state;
  state.stamp_ns = 42;
  state.battery_soc = 0.42;
  state.motion_status = MotionStatus::Walk;
  state.control_source = ControlSource::Sdk;
  state.software_emergency_stop = true;
  state.joint_names = {"fl_hip", "fr_hip", "rl_hip", "rr_hip"};
  state.joint_temperatures_c = {30.0, 31.5, 29.0, 33.25};
  state.valid = true;

  const auto payload = encodeRobotState(state);
  RobotState decoded;
  std::string error;
  ASSERT_TRUE(decodeRobotState(payload.data(), payload.size(), decoded, &error)) << error;
  EXPECT_EQ(decoded.joint_names, state.joint_names);
  ASSERT_EQ(decoded.joint_temperatures_c.size(), 4u);
  EXPECT_DOUBLE_EQ(decoded.joint_temperatures_c[3], 33.25);
  EXPECT_TRUE(decoded.software_emergency_stop);
}

TEST(L2wProtocol, RejectsCorruptionAndTruncation)
{
  const auto payload = encodeMcData(McData{});
  auto frame = encodeFrame(FrameType::McData, 1, payload.data(), payload.size());
  ASSERT_FALSE(frame.empty());

  frame.back() ^= 0xFFu;
  FrameType type{};
  uint32_t seq = 0;
  std::vector<uint8_t> out;
  std::string error;
  EXPECT_FALSE(decodeFrame(frame.data(), frame.size(), type, seq, out, &error));
  EXPECT_EQ(error, "crc mismatch");

  const auto good = encodeFrame(FrameType::McData, 1, payload.data(), payload.size());
  EXPECT_FALSE(decodeFrame(good.data(), good.size() - 2, type, seq, out, &error));
}

TEST(L2wProtocol, RejectsOversizePayload)
{
  std::vector<uint8_t> huge(kFrameMaxPayload + 1, 0);
  EXPECT_TRUE(encodeFrame(FrameType::McData, 1, huge.data(), huge.size()).empty());
}

// --------------------------------------------------------------------------
// UDP loopback: mock -> real socket -> codec (no hardware)
// --------------------------------------------------------------------------

#if defined(__unix__) || defined(__APPLE__)
TEST(L2wProtocol, LoopbackUdpCarriesDocumentedFields)
{
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(fd, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  ASSERT_EQ(::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);

  socklen_t len = sizeof(addr);
  ASSERT_EQ(::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len), 0);
  timeval tv{};
  tv.tv_sec = 2;
  ASSERT_EQ(::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)), 0);

  MockOptions options;
  options.loopback = true;
  options.loopback_host = "127.0.0.1";
  options.loopback_port = ntohs(addr.sin_port);
  options.auto_tick = false;
  MockL2Sdk mock(options);
  SdkCallbacks callbacks;
  ASSERT_EQ(mock.connect(SdkConnection{}, callbacks, 100), SdkResult::Ok);
  ASSERT_TRUE(mock.loopbackOpen());

  mock.tick(0.02);

  uint8_t buffer[512];
  const ssize_t received = ::recv(fd, buffer, sizeof(buffer), 0);
  ASSERT_GT(received, 0) << "no loopback datagram within 2 s";
  ::close(fd);

  FrameType type{};
  uint32_t seq = 0;
  std::vector<uint8_t> payload;
  std::string error;
  ASSERT_TRUE(decodeFrame(buffer, static_cast<size_t>(received), type, seq, payload, &error))
      << error;
  EXPECT_EQ(type, FrameType::McData);
  McData sample;
  ASSERT_TRUE(decodeMcData(payload.data(), payload.size(), sample, &error)) << error;
  EXPECT_TRUE(sample.valid);
  EXPECT_GT(sample.stamp_ns, 0);
}
#endif

// --------------------------------------------------------------------------
// Control state machine
// --------------------------------------------------------------------------

class BridgeFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    MockOptions options;
    options.auto_tick = false;
    auto sdk = std::make_unique<MockL2Sdk>(options);
    mock_ = sdk.get();
    BridgeConfig config;
    config.sdk_timeout_ms = 100;
    config.auto_stand = true;
    config.require_control = true;
    config.cmd_vel_timeout = 0.5;
    config.state_timeout = 1.0;
    config.move_rate_hz = 0.0;  // unit tests exercise every step; cadence has its own test
    bridge_ = std::make_unique<L2Bridge>(std::move(sdk), config, &output_,
                                         [this]() { return clock_.now(); });
  }

  FakeClock clock_;
  RecordingOutput output_;
  MockL2Sdk* mock_ = nullptr;
  std::unique_ptr<L2Bridge> bridge_;
};

TEST_F(BridgeFixture, InitOrderTakesControlBeforeMcConfig)
{
  ASSERT_TRUE(bridge_->init());
  const auto calls = mock_->calls();
  EXPECT_TRUE(hasCall(calls, "connect"));
  EXPECT_TRUE(hasCall(calls, "take_control"));
  EXPECT_TRUE(hasCall(calls, "set_mc_config"));
  EXPECT_LT(indexOfCall(calls, "take_control"), indexOfCall(calls, "set_mc_config"));
  EXPECT_TRUE(bridge_->status().connected);
  EXPECT_TRUE(bridge_->status().has_control);
}

TEST_F(BridgeFixture, StandsUpBeforeDrivingThenClamps)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::StandUp);
  mock_->tick(0.02);

  bridge_->setCommand(5.0, -5.0, 5.0);  // deliberately over the limits
  bridge_->step();                      // not driveable yet -> StandUp + zero

  EXPECT_EQ(bridge_->status().last_reason, "standing_up");
  ASSERT_FALSE(mock_->moveCalls().empty());
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.0);
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vy, 0.0);

  mock_->setMotionStatus(MotionStatus::Walk);
  bridge_->step();  // fresh McData and a driveable posture -> clamped move

  EXPECT_EQ(bridge_->status().last_reason, "move");
  EXPECT_TRUE(bridge_->status().motion_enabled);
  const auto moves = mock_->moveCalls();
  ASSERT_FALSE(moves.empty());
  EXPECT_NEAR(moves.back().vx, 0.6, kTol);
  EXPECT_NEAR(moves.back().vy, -0.6, kTol);
  EXPECT_NEAR(moves.back().yaw_rate, 0.8, kTol);
}

TEST_F(BridgeFixture, CommandWatchdogSendsZero)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  mock_->tick(0.02);
  bridge_->setCommand(0.2, 0.0, 0.0);
  bridge_->step();
  EXPECT_EQ(bridge_->status().last_reason, "move");

  clock_.advance(1.0);  // > cmd_vel_timeout
  bridge_->step();
  EXPECT_EQ(bridge_->status().last_reason, "cmd_timeout");
  EXPECT_FALSE(bridge_->status().motion_enabled);
  ASSERT_FALSE(mock_->moveCalls().empty());
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.0);
  EXPECT_GT(mock_->stopCallCount(), 0);
}

TEST_F(BridgeFixture, InvalidCommandZerosInsteadOfReachingSdk)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  mock_->tick(0.02);
  bridge_->setCommand(std::nan(""), 0.0, 0.0);
  bridge_->step();

  EXPECT_EQ(bridge_->status().last_reason, "invalid_command");
  EXPECT_FALSE(bridge_->status().motion_enabled);
  ASSERT_FALSE(mock_->moveCalls().empty());
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.0);
}

TEST(L2wCadence, ThrottlesMoveVelocityToConfiguredRate)
{
  MockOptions options;
  options.auto_tick = false;
  auto sdk = std::make_unique<MockL2Sdk>(options);
  MockL2Sdk* mock = sdk.get();

  FakeClock clock;
  RecordingOutput output;
  BridgeConfig config;
  config.sdk_timeout_ms = 100;
  config.state_timeout = 1.0;
  config.move_rate_hz = 20.0;  // documented 10-20 Hz window
  L2Bridge bridge(std::move(sdk), config, &output, [&clock]() { return clock.now(); });

  ASSERT_TRUE(bridge.init());
  mock->setMotionStatus(MotionStatus::Walk);
  mock->tick(0.02);
  bridge.setCommand(0.2, 0.0, 0.0);
  bridge.step();
  EXPECT_EQ(bridge.status().last_reason, "move");
  const size_t sent = mock->moveCalls().size();

  bridge.step();  // same control step window -> hold, do not flood the SDK
  EXPECT_EQ(bridge.status().last_reason, "move_hold");
  EXPECT_EQ(mock->moveCalls().size(), sent);

  clock.advance(0.06);  // > 1/20 Hz
  bridge.step();
  EXPECT_EQ(bridge.status().last_reason, "move");
  EXPECT_GT(mock->moveCalls().size(), sent);
}

TEST_F(BridgeFixture, FaultBlocksAndZeros)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  mock_->tick(0.02);
  bridge_->setCommand(0.2, 0.0, 0.0);
  bridge_->step();

  FaultData fault;
  fault.level = FaultLevel::Error;
  fault.code = 7;
  mock_->injectFault(fault);
  bridge_->step();

  EXPECT_TRUE(bridge_->status().fault_blocking);
  EXPECT_EQ(bridge_->status().last_reason, "fault_blocking");
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.0);
}

TEST_F(BridgeFixture, SoftwareEstopBlocksAndZeros)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  mock_->tick(0.02);

  mock_->setSoftwareEmergencyStop(true);
  bridge_->setCommand(0.2, 0.0, 0.0);
  bridge_->step();

  EXPECT_TRUE(bridge_->status().estop);
  EXPECT_EQ(bridge_->status().last_reason, "software_estop");
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.0);
}

TEST_F(BridgeFixture, ControlLostCallbackDoesNotCallSdkUntilStep)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  mock_->tick(0.02);
  bridge_->setCommand(0.2, 0.0, 0.0);
  bridge_->step();
  const int stops_before = mock_->stopCallCount();

  mock_->injectControlLost();  // only latches a flag in the bridge
  EXPECT_EQ(mock_->stopCallCount(), stops_before);

  bridge_->step();
  EXPECT_EQ(bridge_->status().last_reason, "control_lost");
  EXPECT_GT(mock_->stopCallCount(), stops_before);

  // The latch is consumed by exactly one zero command; a still-fresh command resumes.
  const size_t moves_after_stop = mock_->moveCalls().size();
  bridge_->step();
  EXPECT_EQ(bridge_->status().last_reason, "move");
  ASSERT_GT(mock_->moveCalls().size(), moves_after_stop);
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.2);
}

TEST_F(BridgeFixture, StaleMcDataGatesMotion)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  bridge_->setCommand(0.2, 0.0, 0.0);
  bridge_->step();  // no McData has ever arrived

  EXPECT_TRUE(bridge_->status().mc_stale);
  EXPECT_EQ(bridge_->status().last_reason, "mc_stale");
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.0);
}

TEST_F(BridgeFixture, OdometryIsUnanchoredAndStopsWhenStale)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  bridge_->setCommand(0.5, 0.0, 0.0);
  mock_->tick(0.5);
  bridge_->step();

  ASSERT_EQ(output_.odometry.size(), 1u);
  EXPECT_FALSE(output_.odometry[0].anchored);
  EXPECT_NEAR(output_.odometry[0].pose.position.x, mock_->pose().position.x, kTol);
  EXPECT_NEAR(output_.odometry[0].pose.position.y, mock_->pose().position.y, kTol);
  EXPECT_EQ(bridge_->status().odometry_samples, 1u);

  clock_.advance(2.0);  // > state_timeout
  bridge_->step();
  EXPECT_TRUE(bridge_->status().mc_stale);
  EXPECT_EQ(output_.odometry.size(), 1u);  // nothing new published
}

TEST_F(BridgeFixture, ShutdownSendsZeroAndReleasesControl)
{
  ASSERT_TRUE(bridge_->init());
  mock_->setMotionStatus(MotionStatus::Walk);
  mock_->tick(0.02);
  bridge_->setCommand(0.2, 0.0, 0.0);
  bridge_->step();

  bridge_->shutdown();
  EXPECT_TRUE(hasCall(mock_->calls(), "release_control"));
  EXPECT_TRUE(hasCall(mock_->calls(), "disconnect"));
  EXPECT_DOUBLE_EQ(mock_->moveCalls().back().vx, 0.0);
  EXPECT_FALSE(bridge_->status().connected);
}

TEST(L2wTypes, UnsupportedMotionModes)
{
  for (MotionMode mode : {MotionMode::Climb, MotionMode::Slim, MotionMode::SkWalk,
                          MotionMode::Sand})
  {
    EXPECT_TRUE(isUnsupportedMotionMode(mode)) << toString(mode);
    EXPECT_EQ(checkMotionMode(mode), SdkResult::UnsupportedDeviceOperation);
  }
  for (MotionMode mode : {MotionMode::Walk, MotionMode::BalanceStand, MotionMode::Stair,
                          MotionMode::Crawl, MotionMode::CrawlWalk, MotionMode::PosControl,
                          MotionMode::Locked})
  {
    EXPECT_FALSE(isUnsupportedMotionMode(mode)) << toString(mode);
    EXPECT_EQ(checkMotionMode(mode), SdkResult::Ok);
  }
  // Gait is documented for wheeled L2-W / L2-W Ultra only.
  EXPECT_FALSE(isUnsupportedMotionMode(MotionMode::Gait, DeviceType::L2));
  EXPECT_FALSE(isUnsupportedMotionMode(MotionMode::Gait, DeviceType::L2Ultra));
  EXPECT_TRUE(isUnsupportedMotionMode(MotionMode::Gait, DeviceType::L2F));
  EXPECT_TRUE(isUnsupportedMotionMode(MotionMode::Gait, DeviceType::Unknown));
}

TEST(L2wTypes, DeviceTypeParsing)
{
  EXPECT_EQ(parseDeviceType("L2"), DeviceType::L2);
  EXPECT_EQ(parseDeviceType("l2f"), DeviceType::L2F);
  EXPECT_EQ(parseDeviceType("L2_ULTRA"), DeviceType::L2Ultra);
  EXPECT_EQ(parseDeviceType("L2-W"), DeviceType::L2);  // base model maps to L2
  EXPECT_EQ(parseDeviceType("something"), DeviceType::Unknown);
}

// --------------------------------------------------------------------------
// Mock kinematics (the mock's own model, validated numerically)
// --------------------------------------------------------------------------

TEST(L2wKinematics, IntegratesForwardAlongInitialYaw)
{
  MockOptions options;
  options.initial_yaw = M_PI / 2.0;
  MockL2Sdk mock(options);
  SdkCallbacks callbacks;
  ASSERT_EQ(mock.connect(SdkConnection{}, callbacks, 100), SdkResult::Ok);
  ASSERT_EQ(mock.takeControl(100), SdkResult::Ok);
  ASSERT_EQ(mock.moveVelocity(1.0, 0.0, 0.0, 100), SdkResult::Ok);

  mock.tick(1.0);

  EXPECT_NEAR(mock.pose().position.x, 0.0, 1e-6);
  EXPECT_NEAR(mock.pose().position.y, 1.0, 1e-6);
  EXPECT_NEAR(yawFromQuaternion(mock.pose().orientation), M_PI / 2.0, 1e-9);
}

TEST(L2wKinematics, IntegratesYawRateAndKeepsQuaternionNormalised)
{
  MockL2Sdk mock;
  SdkCallbacks callbacks;
  ASSERT_EQ(mock.connect(SdkConnection{}, callbacks, 100), SdkResult::Ok);
  ASSERT_EQ(mock.takeControl(100), SdkResult::Ok);
  ASSERT_EQ(mock.moveVelocity(0.0, 0.0, 0.5, 100), SdkResult::Ok);

  mock.tick(2.0);

  const Quaternion q = mock.pose().orientation;
  EXPECT_NEAR(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z, 1.0, 1e-9);
  EXPECT_NEAR(yawFromQuaternion(q), 1.0, 1e-9);
}

}  // namespace
}  // namespace l2w_ros_control
