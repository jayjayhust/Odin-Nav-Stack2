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

#include "l2w_ros_control/l2w_protocol.hpp"

#include <cstring>
#include <limits>

namespace l2w_ros_control
{
namespace
{

constexpr uint8_t kMagic[4] = {'L', '2', 'W', '1'};

void putU16(std::vector<uint8_t>& out, uint16_t value)
{
  out.push_back(static_cast<uint8_t>(value & 0xFFu));
  out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFu));
}

void putU32(std::vector<uint8_t>& out, uint32_t value)
{
  for (int i = 0; i < 4; ++i)
  {
    out.push_back(static_cast<uint8_t>((value >> (8 * i)) & 0xFFu));
  }
}

void putI64(std::vector<uint8_t>& out, int64_t value)
{
  uint64_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value), "int64 must be 8 bytes");
  std::memcpy(&bits, &value, sizeof(bits));
  for (int i = 0; i < 8; ++i)
  {
    out.push_back(static_cast<uint8_t>((bits >> (8 * i)) & 0xFFu));
  }
}

void putF64(std::vector<uint8_t>& out, double value)
{
  uint64_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  for (int i = 0; i < 8; ++i)
  {
    out.push_back(static_cast<uint8_t>((bits >> (8 * i)) & 0xFFu));
  }
}

bool readU16(const uint8_t*& p, const uint8_t* end, uint16_t& value)
{
  if (end - p < 2)
  {
    return false;
  }
  value = static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
  p += 2;
  return true;
}

bool readU32(const uint8_t*& p, const uint8_t* end, uint32_t& value)
{
  if (end - p < 4)
  {
    return false;
  }
  value = 0;
  for (int i = 0; i < 4; ++i)
  {
    value |= (static_cast<uint32_t>(p[i]) << (8 * i));
  }
  p += 4;
  return true;
}

bool readI64(const uint8_t*& p, const uint8_t* end, int64_t& value)
{
  if (end - p < 8)
  {
    return false;
  }
  uint64_t bits = 0;
  for (int i = 0; i < 8; ++i)
  {
    bits |= (static_cast<uint64_t>(p[i]) << (8 * i));
  }
  std::memcpy(&value, &bits, sizeof(value));
  p += 8;
  return true;
}

bool readF64(const uint8_t*& p, const uint8_t* end, double& value)
{
  if (end - p < 8)
  {
    return false;
  }
  uint64_t bits = 0;
  for (int i = 0; i < 8; ++i)
  {
    bits |= (static_cast<uint64_t>(p[i]) << (8 * i));
  }
  std::memcpy(&value, &bits, sizeof(value));
  p += 8;
  return true;
}

bool readU8(const uint8_t*& p, const uint8_t* end, uint8_t& value)
{
  if (p >= end)
  {
    return false;
  }
  value = *p++;
  return true;
}

}  // namespace

uint32_t crc32(const uint8_t* data, size_t size)
{
  static uint32_t table[256];
  static bool initialised = false;
  if (!initialised)
  {
    for (uint32_t i = 0; i < 256; ++i)
    {
      uint32_t c = i;
      for (int k = 0; k < 8; ++k)
      {
        c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
      }
      table[i] = c;
    }
    initialised = true;
  }
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < size; ++i)
  {
    crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
  }
  return crc ^ 0xFFFFFFFFu;
}

std::vector<uint8_t> encodeFrame(FrameType type, uint32_t seq, const uint8_t* payload, size_t size)
{
  if (size > kFrameMaxPayload)
  {
    return {};
  }
  std::vector<uint8_t> frame;
  frame.reserve(kFrameHeaderSize + size + 4);
  frame.insert(frame.end(), kMagic, kMagic + 4);
  frame.push_back(kFrameVersion);
  frame.push_back(static_cast<uint8_t>(type));
  putU16(frame, 0);
  putU32(frame, seq);
  putU32(frame, static_cast<uint32_t>(size));
  if (size > 0)
  {
    frame.insert(frame.end(), payload, payload + size);
  }
  putU32(frame, crc32(frame.data(), frame.size()));
  return frame;
}

bool decodeFrame(const uint8_t* data, size_t size, FrameType& type, uint32_t& seq,
                 std::vector<uint8_t>& payload, std::string* error)
{
  auto fail = [&](const char* message) {
    if (error != nullptr)
    {
      *error = message;
    }
    return false;
  };

  if (size < kFrameHeaderSize + 4)
  {
    return fail("frame shorter than header+crc");
  }
  if (std::memcmp(data, kMagic, 4) != 0)
  {
    return fail("bad magic");
  }
  if (data[4] != kFrameVersion)
  {
    return fail("unsupported version");
  }
  const uint8_t* p = data + 6;  // skip magic(4) + version(1) + type(1)
  const uint8_t* end = data + size;
  const uint8_t frame_type = data[5];

  uint16_t reserved = 0;
  uint32_t payload_len = 0;
  if (!readU16(p, end, reserved) || !readU32(p, end, seq) || !readU32(p, end, payload_len))
  {
    return fail("truncated header");
  }
  (void)reserved;
  if (payload_len > kFrameMaxPayload)
  {
    return fail("payload too large");
  }
  if (static_cast<size_t>(end - p) != payload_len + 4)
  {
    return fail("length mismatch");
  }
  const uint8_t* payload_begin = p;
  const uint8_t* crc_pos = p + payload_len;
  uint32_t expected_crc = 0;
  const uint8_t* crc_ptr = crc_pos;
  if (!readU32(crc_ptr, end, expected_crc))
  {
    return fail("truncated crc");
  }
  const uint32_t actual_crc = crc32(data, static_cast<size_t>(crc_pos - data));
  if (actual_crc != expected_crc)
  {
    return fail("crc mismatch");
  }
  switch (frame_type)
  {
    case static_cast<uint8_t>(FrameType::McData):
    case static_cast<uint8_t>(FrameType::RobotState):
    case static_cast<uint8_t>(FrameType::Fault):
    case static_cast<uint8_t>(FrameType::Heartbeat):
      type = static_cast<FrameType>(frame_type);
      break;
    default:
      return fail("unknown frame type");
  }
  payload.assign(payload_begin, payload_begin + payload_len);
  return true;
}

std::vector<uint8_t> encodeMcData(const McData& sample)
{
  // Field order mirrors the documented `MotionData` struct (stamp first here
  // because the ONS2 envelope carries it explicitly), plus the ONS2 `valid`
  // byte. This is still the ONS2 test envelope, not the vendor wire format.
  std::vector<uint8_t> out;
  out.reserve(161);
  putI64(out, sample.stamp_ns);
  putF64(out, sample.pose.orientation.w);
  putF64(out, sample.pose.orientation.x);
  putF64(out, sample.pose.orientation.y);
  putF64(out, sample.pose.orientation.z);
  putF64(out, sample.world_velocity.x);
  putF64(out, sample.world_velocity.y);
  putF64(out, sample.world_velocity.z);
  putF64(out, sample.pose.position.x);
  putF64(out, sample.pose.position.y);
  putF64(out, sample.pose.position.z);
  putF64(out, sample.world_angular_velocity.x);
  putF64(out, sample.world_angular_velocity.y);
  putF64(out, sample.world_angular_velocity.z);
  putF64(out, sample.body_velocity.x);
  putF64(out, sample.body_velocity.y);
  putF64(out, sample.body_velocity.z);
  putF64(out, sample.body_angular_velocity.x);
  putF64(out, sample.body_angular_velocity.y);
  putF64(out, sample.body_angular_velocity.z);
  out.push_back(sample.valid ? 1u : 0u);
  return out;
}

bool decodeMcData(const uint8_t* data, size_t size, McData& sample, std::string* error)
{
  const uint8_t* p = data;
  const uint8_t* end = data + size;
  uint8_t valid = 0;
  if (!readI64(p, end, sample.stamp_ns) || !readF64(p, end, sample.pose.orientation.w) ||
      !readF64(p, end, sample.pose.orientation.x) || !readF64(p, end, sample.pose.orientation.y) ||
      !readF64(p, end, sample.pose.orientation.z) || !readF64(p, end, sample.world_velocity.x) ||
      !readF64(p, end, sample.world_velocity.y) || !readF64(p, end, sample.world_velocity.z) ||
      !readF64(p, end, sample.pose.position.x) || !readF64(p, end, sample.pose.position.y) ||
      !readF64(p, end, sample.pose.position.z) || !readF64(p, end, sample.world_angular_velocity.x) ||
      !readF64(p, end, sample.world_angular_velocity.y) ||
      !readF64(p, end, sample.world_angular_velocity.z) || !readF64(p, end, sample.body_velocity.x) ||
      !readF64(p, end, sample.body_velocity.y) || !readF64(p, end, sample.body_velocity.z) ||
      !readF64(p, end, sample.body_angular_velocity.x) ||
      !readF64(p, end, sample.body_angular_velocity.y) ||
      !readF64(p, end, sample.body_angular_velocity.z) || !readU8(p, end, valid))
  {
    if (error != nullptr)
    {
      *error = "truncated McData payload";
    }
    return false;
  }
  if (p != end)
  {
    if (error != nullptr)
    {
      *error = "trailing bytes in McData payload";
    }
    return false;
  }
  sample.valid = (valid != 0);
  return true;
}

std::vector<uint8_t> encodeRobotState(const RobotState& state)
{
  std::vector<uint8_t> out;
  out.reserve(64 + state.joint_names.size() * 16);
  putI64(out, state.stamp_ns);
  putF64(out, state.battery_soc);
  out.push_back(static_cast<uint8_t>(state.motion_status));
  out.push_back(static_cast<uint8_t>(state.control_source));
  out.push_back(state.software_emergency_stop ? 1u : 0u);
  if (state.joint_names.size() > std::numeric_limits<uint16_t>::max())
  {
    return {};
  }
  const auto count = static_cast<uint16_t>(state.joint_names.size());
  putU16(out, count);
  for (size_t i = 0; i < state.joint_names.size(); ++i)
  {
    const std::string& name = state.joint_names[i];
    if (name.size() > std::numeric_limits<uint16_t>::max())
    {
      return {};
    }
    putU16(out, static_cast<uint16_t>(name.size()));
    out.insert(out.end(), name.begin(), name.end());
    const double temperature =
        i < state.joint_temperatures_c.size() ? state.joint_temperatures_c[i] : 0.0;
    putF64(out, temperature);
  }
  out.push_back(state.valid ? 1u : 0u);
  return out;
}

bool decodeRobotState(const uint8_t* data, size_t size, RobotState& state, std::string* error)
{
  const uint8_t* p = data;
  const uint8_t* end = data + size;
  auto fail = [&](const char* message) {
    if (error != nullptr)
    {
      *error = message;
    }
    return false;
  };

  uint8_t motion = 0;
  uint8_t control = 0;
  uint8_t estop = 0;
  uint16_t count = 0;
  if (!readI64(p, end, state.stamp_ns) || !readF64(p, end, state.battery_soc) ||
      !readU8(p, end, motion) || !readU8(p, end, control) || !readU8(p, end, estop) ||
      !readU16(p, end, count))
  {
    return fail("truncated RobotState header");
  }
  state.motion_status = static_cast<MotionStatus>(motion);
  state.control_source = static_cast<ControlSource>(control);
  state.software_emergency_stop = (estop != 0);
  state.joint_names.clear();
  state.joint_temperatures_c.clear();
  for (uint16_t i = 0; i < count; ++i)
  {
    uint16_t name_len = 0;
    if (!readU16(p, end, name_len) || (end - p) < name_len)
    {
      return fail("truncated joint name");
    }
    state.joint_names.emplace_back(reinterpret_cast<const char*>(p), name_len);
    p += name_len;
    double temperature = 0.0;
    if (!readF64(p, end, temperature))
    {
      return fail("truncated joint temperature");
    }
    state.joint_temperatures_c.push_back(temperature);
  }
  uint8_t valid = 0;
  if (!readU8(p, end, valid) || p != end)
  {
    return fail("truncated RobotState tail");
  }
  state.valid = (valid != 0);
  return true;
}

}  // namespace l2w_ros_control
