#pragma once

#include <stdint.h>

namespace HardwareCfg {

constexpr uint32_t kSerialBaud = 115200UL;
constexpr uint32_t kI2cFreq = 400000UL;

constexpr uint8_t kOledWidth = 128;
constexpr uint8_t kOledHeight = 64;
constexpr int8_t kOledReset = -1;
constexpr uint8_t kOledAddr = 0x3C;
constexpr uint8_t kOledAltAddr = 0x3D;

constexpr uint8_t kPcaAddr = 0x40;
constexpr uint8_t kPcaChannels = 16;
constexpr uint8_t kLegCount = 4;
constexpr uint8_t kJointCount = 3;
constexpr uint8_t kBankStride = 4;
constexpr uint8_t kServoFreq = 50;
constexpr uint32_t kPcaOsc = 25000000UL;
constexpr uint16_t kPulseMin = 200;
constexpr uint16_t kPulseMax = 3000;
constexpr uint16_t kPulseMid = 1500;

// 4x4 PCA9685 bank layout: Leg 0..3 -> CH 0..2, 4..6, 8..10, 12..14 (CH 3,7,11,15 unused).
constexpr uint8_t servoChannel(uint8_t leg_idx, uint8_t joint_idx) {
    return static_cast<uint8_t>(leg_idx * kBankStride + joint_idx);
}

}  // namespace HardwareCfg
