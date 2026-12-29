#pragma once

// AUTO-GENERATED from config/servo_calibration.yaml — DO NOT EDIT DIRECTLY.
// Edit config/servo_calibration.yaml and rebuild to update this header.

#include <stdint.h>

#include "config/HardwareCfg.hpp"

struct JointCalCfg {
    uint8_t channel;
    uint16_t min_us;
    uint16_t neutral_us;
    uint16_t max_us;
    int8_t dir_sign;
};

namespace ServoCalibration {

constexpr uint8_t kPwmFreq = 50;
constexpr uint16_t kHardMin = 200;
constexpr uint16_t kHardMax = 2800;

constexpr JointCalCfg kJointCal[HardwareCfg::kLegCount][HardwareCfg::kJointCount] = {
    {  // leg_1_fl
        { 0, 1000, 1600, 2500, +1},  // j1_body (SG90)
        { 1, 1000, 1900, 2500, +1},  // j2_coxa (SG90)
        { 2,  300, 1900, 2400, +1}  // j3_tibia (SG90)
    },
    {  // leg_2_fr
        { 4, 1000, 1600, 2500, +1},  // j1_body (SG90)
        { 5, 1000, 1600, 2500, +1},  // j2_coxa (SG90)
        { 6,  300, 1400, 2400, +1}  // j3_tibia (SG90)
    },
    {  // leg_3_rl
        { 8, 1000, 1600, 2500, +1},  // j1_body (SG90)
        { 9, 1000, 1700, 2500, +1},  // j2_coxa (SG90)
        {10,  300, 1900, 2400, +1}  // j3_tibia (SG90)
    },
    {  // leg_4_rr
        {12, 1000, 1600, 2500, +1},  // j1_body (SG90)
        {13, 1000, 1600, 2500, +1},  // j2_coxa (SG90)
        {14,  300, 1400, 2400, +1}  // j3_tibia (SG90)
    }
};

}  // namespace ServoCalibration
