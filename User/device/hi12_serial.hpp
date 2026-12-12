#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "device/imu/imu_sample.h"

namespace mr::device::hi12 {

// Feed arbitrary UART/DMA chunks; checksum-valid HI91/HI83 frames yield samples.
class SerialReceiver {
 public:
  enum class Result : uint8_t { kNoSample, kSampleReady, kInvalidArgument };
  static constexpr size_t kMaxPayload = 512;
  Result Observe(const uint8_t* bytes, size_t size, uint64_t timestamp_us) {
    if (bytes == nullptr && size != 0) return Result::kInvalidArgument;
    bool produced = false;
    for (size_t i = 0; i < size; ++i) if (Push(bytes[i], timestamp_us)) produced = true;
    return produced ? Result::kSampleReady : Result::kNoSample;
  }
  bool TakeSample(MrImuSample* out) {
    if (out == nullptr || !sample_pending_) return false;
    *out = sample_; sample_pending_ = false; return true;
  }
  uint32_t crc_error_count() const { return crc_error_count_; }
  uint32_t frame_error_count() const { return frame_error_count_; }

 private:
  bool Push(uint8_t byte, uint64_t timestamp_us) {
    if (used_ == 0) {
      if (byte == 0x5A) frame_[used_++] = byte;
      return false;
    }
    if (used_ == 1) {
      if (byte == 0xA5) frame_[used_++] = byte;
      else { used_ = byte == 0x5A ? 1 : 0; if (used_) frame_[0] = byte; }
      return false;
    }
    frame_[used_++] = byte;
    if (used_ == 4) {
      payload_length_ = ReadU16(frame_ + 2);
      if (payload_length_ == 0 || payload_length_ > kMaxPayload) {
        ++frame_error_count_; used_ = 0; return false;
      }
      expected_ = 6 + payload_length_;
    }
    if (expected_ == 0 || used_ < expected_) return false;
    const uint16_t crc = ReadU16(frame_ + 4);
    bool ready = false;
    if (crc != Crc16Xmodem(frame_, frame_ + 6, payload_length_)) ++crc_error_count_;
    else if (DecodeFrame(frame_ + 6, payload_length_, timestamp_us)) ready = true;
    else ++frame_error_count_;
    used_ = expected_ = payload_length_ = 0;
    return ready;
  }
  bool DecodeFrame(const uint8_t* p, size_t n, uint64_t timestamp_us) {
    MrVector3 accel{}, gyro{};
    if (p[0] == 0x91) {
      if (n != 76) return false;
      constexpr float g = 9.8f, d2r = 0.017453292519943295f;
      accel = {ReadF32(p + 12) * g, ReadF32(p + 16) * g, ReadF32(p + 20) * g};
      gyro = {ReadF32(p + 24) * d2r, ReadF32(p + 28) * d2r, ReadF32(p + 32) * d2r};
    } else if (p[0] == 0x83) {
      if (n < 8) return false;
      const uint32_t bitmap = ReadU32(p + 4);
      if ((bitmap & ~0x00000FFFU) != 0) return false;
      size_t offset = 8;
      bool has_accel = false, has_gyro = false;
      for (unsigned bit = 0; bit <= 11; ++bit) {
        if ((bitmap & (1U << bit)) == 0) continue;
        static constexpr uint8_t sizes[12] = {12,12,12,12,16,8,8,4,4,12,12,12};
        const size_t bytes = sizes[bit];
        if (offset + bytes > n) return false;
        if (bit == 0) {
          accel = {ReadF32(p+offset), ReadF32(p+offset+4), ReadF32(p+offset+8)};
          has_accel = true;
        } else if (bit == 1) {
          gyro = {ReadF32(p+offset), ReadF32(p+offset+4), ReadF32(p+offset+8)};
          has_gyro = true;
        }
        offset += bytes;
      }
      if (offset != n || !has_accel || !has_gyro) return false;
    } else return false;
    sample_.acceleration_mps2 = accel;
    sample_.angular_velocity_rad_s = gyro;
    sample_.timestamp_us = timestamp_us;
    sample_.sequence = ++sequence_;
    sample_.valid = true;
    sample_.source = MrImuSource_kHi12Serial;
    sample_pending_ = true;
    return true;
  }
  static uint16_t ReadU16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
  }
  static uint32_t ReadU32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
      (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
  }
  static float ReadF32(const uint8_t* p) {
    const uint32_t bits = ReadU32(p); float value; std::memcpy(&value, &bits, sizeof(value)); return value;
  }
  static uint16_t CrcByte(uint16_t crc, uint8_t byte) {
    crc ^= static_cast<uint16_t>(byte) << 8;
    for (unsigned b=0; b<8; ++b)
      crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1) ^ 0x1021U) : static_cast<uint16_t>(crc << 1);
    return crc;
  }
  static uint16_t Crc16Xmodem(const uint8_t* head, const uint8_t* payload, size_t n) {
    uint16_t crc=0;
    for (size_t i=0;i<4;++i) crc=CrcByte(crc,head[i]);
    for (size_t i=0;i<n;++i) crc=CrcByte(crc,payload[i]);
    return crc;
  }
  uint8_t frame_[6 + kMaxPayload]{};
  size_t used_=0, expected_=0, payload_length_=0;
  MrImuSample sample_{};
  uint32_t sequence_=0, crc_error_count_=0, frame_error_count_=0;
  bool sample_pending_=false;
};
}  // namespace mr::device::hi12
