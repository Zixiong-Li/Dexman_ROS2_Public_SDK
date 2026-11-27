#pragma once

#include <cstdint>

namespace sri_ftsensor
{

constexpr uint8_t kHeader0 = 0xAA;
constexpr uint8_t kHeader1 = 0x55;
constexpr int kFrameSize = 12;
constexpr int kPayloadSize = 9;
constexpr uint8_t kCrcPoly = 0x8C;

struct Wrench
{
  double fx{0.0};
  double fy{0.0};
  double fz{0.0};
  double mx{0.0};
  double my{0.0};
  double mz{0.0};
};

inline uint8_t crc8(const uint8_t * data, int n)
{
  uint8_t crc = 0x00;
  for (int b = 0; b < n; ++b) {
    crc ^= data[b];
    for (int i = 0; i < 8; ++i) {
      const uint8_t lsb = static_cast<uint8_t>(crc & 0x01);
      crc = static_cast<uint8_t>(crc >> 1);
      if (lsb) {
        crc ^= kCrcPoly;
      }
    }
  }
  return crc;
}

// Bit 0 of the 72-bit payload is the MSB of byte 0 (big-endian bitstream).
inline int extractBits(const uint8_t * data, int start_bit, int nbits)
{
  int value = 0;
  for (int i = 0; i < nbits; ++i) {
    const int bit_index = start_bit + i;
    const int byte_i = bit_index / 8;
    const int shift = 7 - (bit_index % 8);
    const int bit = (data[byte_i] >> shift) & 1;
    value = (value << 1) | bit;
  }
  return value;
}

// Sign-magnitude: highest bit is sign, remaining bits are magnitude.
// Force 14-bit /10 → ±819.1 N; torque 10-bit /10 → ±51.1 N·m.
inline double signMagnitude(int raw, int nbits, double scale)
{
  const int sign_bit = 1 << (nbits - 1);
  const int mag = raw & (sign_bit - 1);
  const double value = static_cast<double>(mag) / scale;
  return (raw & sign_bit) ? -value : value;
}

inline bool parseFrame(const uint8_t * frame, Wrench & out)
{
  if (frame[0] != kHeader0 || frame[1] != kHeader1) {
    return false;
  }
  const uint8_t * payload = frame + 2;
  if (crc8(payload, kPayloadSize) != frame[11]) {
    return false;
  }
  out.fx = signMagnitude(extractBits(payload, 0, 14), 14, 10.0);
  out.fy = signMagnitude(extractBits(payload, 14, 14), 14, 10.0);
  out.fz = signMagnitude(extractBits(payload, 28, 14), 14, 10.0);
  out.mx = signMagnitude(extractBits(payload, 42, 10), 10, 10.0);
  out.my = signMagnitude(extractBits(payload, 52, 10), 10, 10.0);
  out.mz = signMagnitude(extractBits(payload, 62, 10), 10, 10.0);
  return true;
}

}  // namespace sri_ftsensor
