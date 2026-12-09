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
 * @file l2w_protocol.hpp
 * @brief ONS2 loopback envelope for SDK-shaped frames.
 *
 * IMPORTANT: this is **not** the vendor wire protocol. The vendor transports
 * (UDP 8082, WebSocket 8081) are internal to `robot_sdk::SDKClient` and their
 * frame layout is not published. This envelope exists only so the bridge can be
 * exercised end-to-end without hardware: the mock SDK encodes documented
 * `McData` / `RobotState` fields into a self-describing frame, sends it over a
 * real UDP socket on 127.0.0.1, and the test decodes it. Never point a real
 * robot at this codec.
 *
 * Layout (little-endian):
 *   magic "L2W1" | version u8 | type u8 | reserved u16 | seq u32 |
 *   payload_len u32 | payload | crc32(header + payload) u32
 */
#ifndef L2W_ROS_CONTROL_L2W_PROTOCOL_HPP
#define L2W_ROS_CONTROL_L2W_PROTOCOL_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "l2w_ros_control/l2w_types.hpp"

namespace l2w_ros_control
{

enum class FrameType : uint8_t
{
  McData = 1,
  RobotState = 2,
  Fault = 3,
  Heartbeat = 4,
};

constexpr size_t kFrameHeaderSize = 16;
constexpr size_t kFrameMaxPayload = 4096;
constexpr uint8_t kFrameVersion = 1;

uint32_t crc32(const uint8_t* data, size_t size);

/** @brief Wrap @p payload into the loopback envelope. Empty vector on oversize input. */
std::vector<uint8_t> encodeFrame(FrameType type, uint32_t seq, const uint8_t* payload, size_t size);

/**
 * @brief Validate and split one frame.
 * @return false on short input, bad magic/version, oversize length or CRC mismatch.
 */
bool decodeFrame(const uint8_t* data, size_t size, FrameType& type, uint32_t& seq,
                 std::vector<uint8_t>& payload, std::string* error = nullptr);

std::vector<uint8_t> encodeMcData(const McData& sample);
bool decodeMcData(const uint8_t* data, size_t size, McData& sample, std::string* error = nullptr);

std::vector<uint8_t> encodeRobotState(const RobotState& state);
bool decodeRobotState(const uint8_t* data, size_t size, RobotState& state, std::string* error = nullptr);

}  // namespace l2w_ros_control

#endif  // L2W_ROS_CONTROL_L2W_PROTOCOL_HPP
