#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace qrby_hand
{

constexpr uint8_t kHeader = 0x5A;
constexpr uint8_t kTail = 0x5D;
constexpr uint8_t kCmdMove = 0x10;
constexpr uint8_t kCmdStop = 0x20;
constexpr uint8_t kCmdResume = 0x30;
constexpr uint8_t kCmdForceParam = 0x40;
constexpr uint8_t kCmdForceRun = 0x4A;
constexpr uint8_t kCmdForceQuery = 0x4B;
constexpr uint8_t kCmdAngleQuery = 0xF1;
constexpr int kMotorCount = 6;
constexpr int kFingerCount = 5;
constexpr int kTaxelsPerFinger = 16;
constexpr int kTactileRawCount = kFingerCount * kTaxelsPerFinger;
constexpr int kTactileFrameSize = 172;
constexpr int kMoveFrameSize = 17;

inline uint8_t checksum(const uint8_t * frame, int checksum_index)
{
  unsigned sum = 0;
  for (int i = 1; i < checksum_index; ++i) {
    sum += frame[i];
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

inline uint8_t clampAngle(int value)
{
  return static_cast<uint8_t>(std::clamp(value, 0, 90));
}

inline std::array<uint8_t, kMoveFrameSize> makeMoveFrame(
  uint8_t command, const std::array<uint8_t, kMotorCount> & enables,
  const std::array<uint8_t, kMotorCount> & angles)
{
  std::array<uint8_t, kMoveFrameSize> frame{
    kHeader,
    command,
    0x11,
    enables[0],
    angles[0],
    enables[1],
    angles[1],
    enables[2],
    angles[2],
    enables[3],
    angles[3],
    enables[4],
    angles[4],
    enables[5],
    angles[5],
    0x00,
    kTail,
  };
  frame[15] = checksum(frame.data(), 15);
  return frame;
}

inline std::array<uint8_t, 7> makeShortFrame(uint8_t command, uint8_t control)
{
  std::array<uint8_t, 7> frame{kHeader, command, 0x07, 0x00, control, 0x00, kTail};
  frame[5] = checksum(frame.data(), 5);
  return frame;
}

// Query the six motor encoder/position values. The hand replies with:
// 5A F1 0C 01 a0 a1 a2 a3 a4 a5 checksum 5D
inline std::array<uint8_t, 7> makeAngleQueryFrame()
{
  return makeShortFrame(kCmdAngleQuery, 0x00);
}

// Poll all five tactile arrays. Matches the working Python SerialHandController.
inline std::array<uint8_t, 7> makeTactilePollFrame()
{
  return {kHeader, 0x02, 0x07, 0x00, 0x01, 0x0A, kTail};
}

inline std::array<uint8_t, 40> makeForceParamFrame(
  const std::array<uint8_t, kMotorCount> & enable,
  const std::array<uint8_t, kMotorCount> & speed,
  const std::array<uint8_t, kMotorCount> & start_angle,
  const std::array<uint8_t, kMotorCount> & max_angle,
  const std::array<uint16_t, kMotorCount> & threshold)
{
  std::array<uint8_t, 40> frame{};
  frame[0] = kHeader;
  frame[1] = kCmdForceParam;
  frame[2] = 0x28;
  frame[3] = 0x00;
  for (int i = 0; i < kMotorCount; ++i) {
    const int o = 4 + i * 6;
    frame[o] = enable[i] ? 1 : 0;
    frame[o + 1] = speed[i];
    frame[o + 2] = clampAngle(start_angle[i]);
    frame[o + 3] = clampAngle(max_angle[i]);
    frame[o + 4] = static_cast<uint8_t>((threshold[i] >> 8) & 0xFF);
    frame[o + 5] = static_cast<uint8_t>(threshold[i] & 0xFF);
  }
  frame[38] = checksum(frame.data(), 38);
  frame[39] = kTail;
  return frame;
}

inline bool parseTactileFrame(
  const uint8_t * data, size_t n, std::array<uint16_t, kTactileRawCount> & raw,
  std::array<double, kFingerCount> & finger_sum, double divisor)
{
  if (n != static_cast<size_t>(kTactileFrameSize) || divisor <= 0.0) {
    return false;
  }
  const uint8_t * payload = data + 10;
  for (int i = 0; i < kTactileRawCount; ++i) {
    raw[static_cast<size_t>(i)] = static_cast<uint16_t>(
      (static_cast<uint16_t>(payload[2 * i]) << 8) | payload[2 * i + 1]);
  }
  for (int finger = 0; finger < kFingerCount; ++finger) {
    unsigned sum = 0;
    for (int t = 0; t < kTaxelsPerFinger; ++t) {
      sum += raw[static_cast<size_t>(finger * kTaxelsPerFinger + t)];
    }
    finger_sum[static_cast<size_t>(finger)] = static_cast<double>(sum) / divisor;
  }
  return true;
}

inline bool parseAngleReply(const uint8_t * data, size_t n, std::array<uint8_t, kMotorCount> & angles)
{
  // 5A F1 0C 01 a0 a1 a2 a3 a4 a5 checksum 5D
  constexpr size_t kReplySize = 12;
  if (n != kReplySize || data[0] != kHeader || data[1] != kCmdAngleQuery ||
    data[2] != 0x0C || data[3] != 0x01 || data[11] != kTail ||
    checksum(data, 10) != data[10])
  {
    return false;
  }
  for (int i = 0; i < kMotorCount; ++i) {
    angles[static_cast<size_t>(i)] = clampAngle(data[4 + i]);
  }
  return true;
}

}  // namespace qrby_hand
