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

}  // namespace HardwareCfg
