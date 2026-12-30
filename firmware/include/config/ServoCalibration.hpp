#pragma once

// AUTO-GENERATED from config/servo_calibration.yaml — DO NOT EDIT DIRECTLY.
// Edit config/servo_calibration.yaml and rebuild to update this header.

#include <stdint.h>

#include "config/HardwareCfg.hpp"

struct JointCalCfg {
    uint8_t channel;
    uint16_t min_us;
    uint16_t max_us;
    uint16_t zero_us;    // pulse (us) at 0 deg (stretched flat)
    float stand_deg;     // nominal standing pose angle (deg)
    float slope_neg;     // signed us/deg for angle < 0
    float slope_pos;     // signed us/deg for angle >= 0
};

namespace ServoCalibration {

constexpr uint8_t kPwmFreq = 50;
constexpr uint16_t kHardMin = 200;
constexpr uint16_t kHardMax = 3000;

constexpr uint16_t kGaitDefMs = 4000;
constexpr uint16_t kGaitMinMs = 1200;
constexpr uint16_t kGaitMaxMs = 8000;
constexpr uint16_t kGaitStepMs = 200;

constexpr float kL1M = 0.0280f;
constexpr float kL2M = 0.0550f;
constexpr float kL3M = 0.0780f;
constexpr float kBodyHxM = 0.0350f;
constexpr float kBodyHyM = 0.0350f;
constexpr float kStanceRM = 0.0750f;
constexpr float kStanceZM = -0.0600f;
constexpr float kStepHM = 0.0220f;
constexpr float kCrawlSwayM = 0.0120f;

// Leg order: 0=FL (CH0..2), 1=RL (CH4..6), 2=FR (CH8..10), 3=RR (CH12..14).
constexpr JointCalCfg kJointCal[HardwareCfg::kLegCount][HardwareCfg::kJointCount] = {
    {  // leg_1_fl
        { 0,  300, 3000, 2230,  -45.0f, +13.667f, +13.500f},  // j1_body (SG90)
        { 1,  300, 3000, 1220,  -35.0f, -12.333f, -11.000f},  // j2_coxa (SG90)
        { 2,  300, 3000,  485,  115.0f, +12.333f, +12.500f}  // j3_tibia (SG90)
    },
    {  // leg_2_rl
        { 4,  300, 3000, 1145,   45.0f,  +7.250f, +12.500f},  // j1_body (SG90)
        { 5,  300, 3000, 2000,  -35.0f, +11.111f, +11.111f},  // j2_coxa (SG90)
        { 6,  300, 3000, 2800,  115.0f, -12.333f, -12.333f}  // j3_tibia (SG90)
    },
    {  // leg_3_fr
        { 8,  300, 3000, 1130,   45.0f, +12.667f, +12.722f},  // j1_body (SG90)
        { 9,  300, 3000, 2000,  -35.0f, +11.667f,  +8.889f},  // j2_coxa (SG90)
        {10,  300, 3000, 2650,  115.0f, -10.000f, -11.667f}  // j3_tibia (SG90)
    },
    {  // leg_4_rr
        {12,  300, 3000, 2120,  -45.0f, +12.667f, +12.667f},  // j1_body (SG90)
        {13,  300, 3000, 1400,  -35.0f, -12.111f,  -9.444f},  // j2_coxa (SG90)
        {14,  300, 3000,  560,  115.0f, +22.000f, +12.222f}  // j3_tibia (SG90)
    }
};

}  // namespace ServoCalibration
