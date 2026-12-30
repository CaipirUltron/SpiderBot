#include <Arduino.h>
#include <Wire.h>
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "config/HardwareCfg.hpp"
#include "config/ServoCalibration.hpp"
#include "core/GaitEngine.hpp"
#include "core/LegKinematics.hpp"
#include "drivers/ServoDriver.hpp"
#include "utils/I2cScanner.hpp"

namespace {

constexpr uint8_t kLineMax = 48;
constexpr uint32_t kGaitTickMs = 20UL;      // 50 Hz smooth gait update
constexpr int8_t kSpreadStepPct = 2;        // % change per Up/Down arrow in spread mode
constexpr float kHalfPi = 1.57079633f;
constexpr float kDegToRad = 0.0174532925f;

// Default preset body velocities (m/s and rad/s).
constexpr float kDefLinVel = 0.040f;   // 40 mm/s forward/back
constexpr float kDefLatVel = 0.030f;   // 30 mm/s strafe left/right
constexpr float kDefYawVel = 0.60f;    // ~34 deg/s turn in place

enum class EscState : uint8_t {
    None,
    GotEsc,
    GotBracket,
};

enum class CliMode : uint8_t {
    Joint,
    Gait,
    Spread,
};

const char* const kLegNames[HardwareCfg::kLegCount] = {"FL", "RL", "FR", "RR"};
const char* const kJointNames[HardwareCfg::kJointCount] = {"J1 Body ", "J2 Coxa ", "J3 Tibia"};

ServoDriver g_servos(ServoCfg{}, Wire);
GaitEngine g_gait;
LegGeom g_geom{ServoCalibration::kL1M, ServoCalibration::kL2M, ServoCalibration::kL3M};
I2cScanResult g_scan;

char g_line[kLineMax] = {};
uint8_t g_line_len = 0;
uint8_t g_sel_leg = 0;
uint8_t g_sel_joint = 0;
EscState g_esc = EscState::None;
CliMode g_mode = CliMode::Joint;
bool g_inline_line = false;
bool g_unclamped[HardwareCfg::kLegCount][HardwareCfg::kJointCount] = {};

uint32_t g_gait_tick_ms = 0;
int8_t g_spread_pct = 0;   // -100 (closed/belly) .. 0 (standing) .. +100 (open/up)
int8_t g_spread_leg = -1;  // -1 = all 4 legs, 0..3 = single leg

// Piecewise-linear angle (deg) -> pulse (us) using signed YAML slopes.
uint16_t degToUs(const JointCalCfg& cal, float deg, bool clamp_limits) {
    float slope = (deg >= 0.0f) ? cal.slope_pos : cal.slope_neg;
    float raw_us = static_cast<float>(cal.zero_us) + slope * deg;
    if (raw_us < 0.0f) {
        raw_us = 0.0f;
    }
    int32_t pulse = static_cast<int32_t>(raw_us + 0.5f);
    if (clamp_limits) {
        pulse = constrain(pulse, static_cast<int32_t>(cal.min_us), static_cast<int32_t>(cal.max_us));
    }
    return static_cast<uint16_t>(pulse);
}

// Inverse piecewise-linear pulse (us) -> approximate angle (deg) for telemetry display.
float usToDeg(const JointCalCfg& cal, uint16_t pulse_us) {
    float diff = static_cast<float>(pulse_us) - static_cast<float>(cal.zero_us);
    bool is_pos = (cal.slope_pos > 0.0f) ? (diff >= 0.0f) : (diff <= 0.0f);
    float slope = is_pos ? cal.slope_pos : cal.slope_neg;
    return diff / slope;
}

void printJointState(uint8_t leg_idx, uint8_t joint_idx) {
    const JointCalCfg& cal = ServoCalibration::kJointCal[leg_idx][joint_idx];
    uint8_t ch = cal.channel;
    Serial.print(F("Leg "));
    Serial.print(leg_idx + 1);
    Serial.print(F(" ("));
    Serial.print(kLegNames[leg_idx]);
    Serial.print(F(") "));
    Serial.print(kJointNames[joint_idx]);
    Serial.print(F(" [CH"));
    if (ch < 10) {
        Serial.print('0');
    }
    Serial.print(ch);
    Serial.print(F("] -> "));

    if (!g_servos.isActive(ch)) {
        Serial.print(F("OFF"));
    } else {
        uint16_t us = g_servos.pulseUs(ch);
        Serial.print(us);
        Serial.print(F(" us ("));
        Serial.print(usToDeg(cal, us), 1);
        Serial.print(F(" deg)"));
    }
    Serial.print(F("  ["));
    Serial.print(cal.min_us);
    Serial.print(F(".."));
    Serial.print(cal.max_us);
    Serial.print(']');
    if (g_unclamped[leg_idx][joint_idx]) {
        Serial.print(F(" [UNCLAMPED]"));
    }
    Serial.println();
}

void printMenu() {
    Serial.println(F("=== Spider Leg Calibration CLI (50 Hz, 3-Point Angle Cal) ==="));
    Serial.println(F("  PCA 4x4 Map: L1(FL)=0..2  L2(RL)=4..6  L3(FR)=8..10  L4(RR)=12..14"));
    Serial.println(F("  a <leg> <j> <deg>   Set joint angle in deg (e.g. 'a 1 2 -35')"));
    Serial.println(F("  ik <leg> <x> <y> <z> Move foot to local (x,y,z) mm via IK (e.g. 'ik 1 75 0 -60')"));
    Serial.println(F("  s <leg> <j> <us>    Set raw pulse in us (e.g. 's 1 2 1650')"));
    Serial.println(F("  sel <leg> <j>       Select joint (leg: 1-4 or fl/rl/fr/rr, j: 1-3)"));
    Serial.println(F("  Up / Down arrows    Joint: +/-1 us | Gait: faster/slower | Spread: open/close"));
    Serial.println(F("  +<val> / -<val>     Coarse nudge (us in Joint mode; % in Spread mode)"));
    Serial.println(F("  n / zero / off      Standing stance / 0 deg stretched / relax PWM"));
    Serial.println(F("  gait [crawl|trot|off] Start IK gait (Up/Down adjusts speed)"));
    Serial.println(F("  fwd|back|left|right|turnl|turnr  Preset IK walk directions"));
    Serial.println(F("  vel <vx> <vy> <wz>  Custom twist (mm/s, mm/s, deg/s; e.g. 'vel 40 0 0')"));
    Serial.println(F("  spread [leg|all|off] Open/close all 4 legs or one leg w/ Up/Down"));
    Serial.println(F("  stop                Exit Gait or Spread and return to standing stance"));
    Serial.println(F("  unclamp / clamp     Per-joint limit override ('unclamp [leg j|all]')"));
    Serial.println(F("  p / ?               Print all 12 joints / reprint this menu"));
    Serial.print(F("Selected: "));
    printJointState(g_sel_leg, g_sel_joint);
}

void printAllStatus() {
    Serial.println(F("--- All 4 Legs (Unused PCA CH: 3, 7, 11, 15) ---"));
    for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
        for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
            bool is_sel = (leg == g_sel_leg && joint == g_sel_joint);
            Serial.print(is_sel ? F("* ") : F("  "));
            printJointState(leg, joint);
        }
    }
}

void moveLegStand(uint8_t leg_idx) {
    for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
        const JointCalCfg& cal = ServoCalibration::kJointCal[leg_idx][joint];
        g_servos.setPulseUs(cal.channel, degToUs(cal, cal.stand_deg, true));
    }
    for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
        Serial.print(F("  "));
        printJointState(leg_idx, joint);
    }
}

void moveAllStand() {
    Serial.println(F("[INIT] Moving all 4 legs to calibrated standing stance..."));
    for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
        for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
            const JointCalCfg& cal = ServoCalibration::kJointCal[leg][joint];
            g_servos.setPulseUs(cal.channel, degToUs(cal, cal.stand_deg, true));
        }
    }
    printAllStatus();
    Serial.println(F("[OK] All 12 servos at standing stance."));
}

void moveLegZero(uint8_t leg_idx) {
    for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
        const JointCalCfg& cal = ServoCalibration::kJointCal[leg_idx][joint];
        g_servos.setPulseUs(cal.channel, degToUs(cal, 0.0f, true));
    }
    for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
        Serial.print(F("  "));
        printJointState(leg_idx, joint);
    }
}

void moveAllZero() {
    Serial.println(F("[ZERO] Moving all 4 legs to 0 deg stretched pose..."));
    for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
        for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
            const JointCalCfg& cal = ServoCalibration::kJointCal[leg][joint];
            g_servos.setPulseUs(cal.channel, degToUs(cal, 0.0f, true));
        }
    }
    printAllStatus();
}

bool parseLeg(const char* tok, uint8_t& leg_out) {
    if (tok == nullptr) {
        return false;
    }
    if (strcmp(tok, "fl") == 0 || strcmp(tok, "1") == 0) {
        leg_out = 0;
        return true;
    }
    if (strcmp(tok, "rl") == 0 || strcmp(tok, "2") == 0) {
        leg_out = 1;
        return true;
    }
    if (strcmp(tok, "fr") == 0 || strcmp(tok, "3") == 0) {
        leg_out = 2;
        return true;
    }
    if (strcmp(tok, "rr") == 0 || strcmp(tok, "4") == 0) {
        leg_out = 3;
        return true;
    }
    Serial.println(F("[ERR] Leg must be 1..4 or fl/rl/fr/rr."));
    return false;
}

bool parseJoint(const char* tok, uint8_t& joint_out) {
    if (tok == nullptr) {
        return false;
    }
    if (tok[0] == 'j' && tok[1] != '\0') {
        tok = tok + 1;
    }
    int val = atoi(tok);
    if (val < 1 || val > HardwareCfg::kJointCount) {
        Serial.println(F("[ERR] Joint must be 1..3 (or j1..j3)."));
        return false;
    }
    joint_out = static_cast<uint8_t>(val - 1);
    return true;
}

void setJointUnclamped(uint8_t leg_idx, uint8_t joint_idx, bool unclamped) {
    g_unclamped[leg_idx][joint_idx] = unclamped;
    Serial.print(unclamped ? F("[UNCLAMP] ") : F("[CLAMP] "));
    printJointState(leg_idx, joint_idx);
}

void setAllUnclamped(bool unclamped) {
    for (uint8_t l = 0; l < HardwareCfg::kLegCount; ++l) {
        for (uint8_t j = 0; j < HardwareCfg::kJointCount; ++j) {
            g_unclamped[l][j] = unclamped;
        }
    }
    Serial.println(unclamped ? F("[UNCLAMP] All 12 joints unclamped (NO limits!).")
                             : F("[CLAMP] All 12 joints clamped to YAML limits."));
}

void applyPulseAndLog(uint8_t leg_idx, uint8_t joint_idx, uint16_t req_us) {
    const JointCalCfg& cal = ServoCalibration::kJointCal[leg_idx][joint_idx];
    bool unclamped = g_unclamped[leg_idx][joint_idx];
    uint16_t safe_us = req_us;
    if (!unclamped) {
        if (safe_us < cal.min_us) {
            safe_us = cal.min_us;
        } else if (safe_us > cal.max_us) {
            safe_us = cal.max_us;
        }
    }

    uint16_t applied = 0;
    if (!g_servos.setPulseUs(cal.channel, safe_us, &applied, !unclamped)) {
        Serial.println(F("[ERR] Failed to update servo."));
        return;
    }
    g_sel_leg = leg_idx;
    g_sel_joint = joint_idx;
    if (!unclamped && applied != req_us) {
        Serial.print(F("[WARN] Clamped to joint limit ["));
        Serial.print(cal.min_us);
        Serial.print(F(".."));
        Serial.print(cal.max_us);
        Serial.println(F("] us"));
    }
    Serial.print(F("[SET] "));
    printJointState(leg_idx, joint_idx);
}

void exitSpecialMode(bool return_stand) {
    if (g_mode == CliMode::Joint) {
        return;
    }
    if (g_inline_line) {
        Serial.println();
        g_inline_line = false;
    }
    Serial.println((g_mode == CliMode::Gait) ? F("[GAIT] Stopped.") : F("[SPREAD] Exited."));
    g_mode = CliMode::Joint;
    if (return_stand) {
        moveAllStand();
    }
}

void printGaitSpeedInline() {
    uint16_t period = g_gait.periodMs();
    Serial.print(F("\r\033[K[GAIT "));
    Serial.print((g_gait.type() == GaitType::Crawl) ? F("CRAWL") : F("TROT"));
    Serial.print(F("] T="));
    Serial.print(period);
    Serial.print(F(" ms | v=("));
    Serial.print(g_gait.twist().vx * 1000.0f, 0);
    Serial.print(',');
    Serial.print(g_gait.twist().vy * 1000.0f, 0);
    Serial.print(F(") mm/s, wz="));
    Serial.print(g_gait.twist().wz * 57.2958f, 0);
    Serial.print(F(" deg/s"));
    if (period == ServoCalibration::kGaitMinMs) {
        Serial.print(F(" [MAX]"));
    } else if (period == ServoCalibration::kGaitMaxMs) {
        Serial.print(F(" [MIN]"));
    }
    g_inline_line = true;
}

void startGait(GaitType type, const BodyTwist* twist = nullptr) {
    if (g_mode == CliMode::Spread) {
        exitSpecialMode(false);
    } else if (g_mode == CliMode::Gait && g_inline_line) {
        Serial.println();
        g_inline_line = false;
    }
    g_gait.setType(type);
    if (twist != nullptr) {
        g_gait.setTwist(*twist);
    } else {
        const BodyTwist& cur = g_gait.twist();
        if (fabsf(cur.vx) < 1e-4f && fabsf(cur.vy) < 1e-4f && fabsf(cur.wz) < 1e-4f) {
            g_gait.setTwist(BodyTwist{kDefLinVel, 0.0f, 0.0f});
        }
    }
    if (g_mode != CliMode::Gait) {
        g_gait.resetPhase();
    }
    g_mode = CliMode::Gait;
    g_gait_tick_ms = millis();
    Serial.println(F("[GAIT] IK gait active (Up=faster, Down=slower, fwd/back/left/right/turnl/turnr, 'stop' to halt)."));
    printGaitSpeedInline();
}

void adjustGaitSpeed(int16_t delta_ms) {
    int32_t next_ms = static_cast<int32_t>(g_gait.periodMs()) + delta_ms;
    if (next_ms < static_cast<int32_t>(ServoCalibration::kGaitMinMs)) {
        next_ms = ServoCalibration::kGaitMinMs;
    } else if (next_ms > static_cast<int32_t>(ServoCalibration::kGaitMaxMs)) {
        next_ms = ServoCalibration::kGaitMaxMs;
    }
    g_gait.setPeriodMs(static_cast<uint16_t>(next_ms));
    printGaitSpeedInline();
}

// Spread mode: +100% opens upward (-deg toward Up), -100% closes toward belly (+deg).
uint16_t evalSpreadPulse(const JointCalCfg& cal, int8_t pct) {
    float delta_deg = -0.60f * static_cast<float>(pct);  // +/-60 deg around stand_deg
    return degToUs(cal, cal.stand_deg + delta_deg, true);
}

void applySpreadPose() {
    uint8_t first_leg = (g_spread_leg < 0) ? 0 : static_cast<uint8_t>(g_spread_leg);
    uint8_t last_leg = (g_spread_leg < 0) ? (HardwareCfg::kLegCount - 1) : first_leg;
    uint16_t last_j2 = 0;
    uint16_t last_j3 = 0;

    for (uint8_t leg = first_leg; leg <= last_leg; ++leg) {
        const JointCalCfg& c_body = ServoCalibration::kJointCal[leg][0];
        const JointCalCfg& c_coxa = ServoCalibration::kJointCal[leg][1];
        const JointCalCfg& c_tibia = ServoCalibration::kJointCal[leg][2];

        last_j2 = evalSpreadPulse(c_coxa, g_spread_pct);
        last_j3 = evalSpreadPulse(c_tibia, g_spread_pct);
        g_servos.setPulseUs(c_body.channel, degToUs(c_body, c_body.stand_deg, true), nullptr, true);
        g_servos.setPulseUs(c_coxa.channel, last_j2, nullptr, true);
        g_servos.setPulseUs(c_tibia.channel, last_j3, nullptr, true);
    }

    Serial.print(F("\r\033[K[SPREAD] "));
    if (g_spread_leg < 0) {
        Serial.print(F("All 4 legs"));
    } else {
        Serial.print(F("Leg "));
        Serial.print(g_spread_leg + 1);
        Serial.print(F(" ("));
        Serial.print(kLegNames[g_spread_leg]);
        Serial.print(')');
    }
    Serial.print(F(" | Pose: "));
    if (g_spread_pct > 0) {
        Serial.print('+');
    }
    Serial.print(g_spread_pct);
    Serial.print('%');
    if (g_spread_leg >= 0) {
        Serial.print(F(" (J2="));
        Serial.print(last_j2);
        Serial.print(F(" us, J3="));
        Serial.print(last_j3);
        Serial.print(F(" us)"));
    }
    if (g_spread_pct == 100) {
        Serial.print(F(" [MAX OPEN]"));
    } else if (g_spread_pct == -100) {
        Serial.print(F(" [MAX CLOSED]"));
    }
    g_inline_line = true;
}

void startSpread(int8_t leg_idx) {
    if (g_mode == CliMode::Gait) {
        exitSpecialMode(false);
    } else if (g_mode == CliMode::Spread && g_inline_line) {
        Serial.println();
        g_inline_line = false;
    }
    g_mode = CliMode::Spread;
    g_spread_leg = leg_idx;
    g_spread_pct = 0;
    Serial.println(F("[SPREAD] Active (Up=open, Down=close, +/-N=coarse %, 'stop' to exit)."));
    applySpreadPose();
}

void nudgeSpread(int8_t delta_pct) {
    int16_t next_pct = static_cast<int16_t>(g_spread_pct) + delta_pct;
    if (next_pct < -100) {
        next_pct = -100;
    } else if (next_pct > 100) {
        next_pct = 100;
    }
    g_spread_pct = static_cast<int8_t>(next_pct);
    applySpreadPose();
}

void updateGait(uint32_t now_ms) {
    if (g_mode != CliMode::Gait) {
        return;
    }
    uint32_t dt_ms = now_ms - g_gait_tick_ms;
    if (dt_ms < kGaitTickMs) {
        return;
    }
    g_gait_tick_ms = now_ms;

    JointAngles q_legs[HardwareCfg::kLegCount];
    g_gait.update(static_cast<float>(dt_ms) * 0.001f, q_legs);

    for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
        const JointCalCfg& c_body = ServoCalibration::kJointCal[leg][0];
        const JointCalCfg& c_coxa = ServoCalibration::kJointCal[leg][1];
        const JointCalCfg& c_tibia = ServoCalibration::kJointCal[leg][2];

        g_servos.setPulseUs(c_body.channel, degToUs(c_body, q_legs[leg].q1_deg, true), nullptr, true);
        g_servos.setPulseUs(c_coxa.channel, degToUs(c_coxa, q_legs[leg].q2_deg, true), nullptr, true);
        g_servos.setPulseUs(c_tibia.channel, degToUs(c_tibia, q_legs[leg].q3_deg, true), nullptr, true);
    }
}

void processLine(char* line) {
    for (char* p = line; *p != '\0'; ++p) {
        *p = static_cast<char>(tolower(static_cast<unsigned char>(*p)));
    }

    char* cmd = strtok(line, " \t");
    if (cmd == nullptr) {
        return;
    }

    if (cmd[0] == '+' || cmd[0] == '-') {
        int delta = atoi(cmd);
        if (g_mode == CliMode::Spread) {
            nudgeSpread(static_cast<int8_t>(constrain(delta, -100, 100)));
            return;
        }
        exitSpecialMode(false);
        uint8_t ch = ServoCalibration::kJointCal[g_sel_leg][g_sel_joint].channel;
        int32_t next_us = static_cast<int32_t>(g_servos.pulseUs(ch)) + delta;
        if (next_us < 0) {
            next_us = 0;
        }
        applyPulseAndLog(g_sel_leg, g_sel_joint, static_cast<uint16_t>(next_us));
        return;
    }

    if (strcmp(cmd, "?") == 0 || strcmp(cmd, "help") == 0) {
        printMenu();
        return;
    }

    if (strcmp(cmd, "p") == 0 || strcmp(cmd, "status") == 0) {
        printAllStatus();
        return;
    }

    if (strcmp(cmd, "gait") == 0) {
        char* arg = strtok(nullptr, " \t");
        if (arg == nullptr) {
            if (g_mode == CliMode::Gait) {
                exitSpecialMode(true);
            } else {
                startGait(g_gait.type());
            }
        } else if (strcmp(arg, "crawl") == 0 || strcmp(arg, "on") == 0 || strcmp(arg, "1") == 0) {
            startGait(GaitType::Crawl);
        } else if (strcmp(arg, "trot") == 0) {
            startGait(GaitType::Trot);
        } else if (strcmp(arg, "off") == 0 || strcmp(arg, "0") == 0) {
            exitSpecialMode(true);
        } else {
            Serial.println(F("[ERR] Usage: gait [crawl|trot|on|off]"));
        }
        return;
    }

    if (strcmp(cmd, "fwd") == 0) {
        BodyTwist tw{kDefLinVel, 0.0f, 0.0f};
        startGait(g_gait.type(), &tw);
        return;
    }
    if (strcmp(cmd, "back") == 0) {
        BodyTwist tw{-kDefLinVel, 0.0f, 0.0f};
        startGait(g_gait.type(), &tw);
        return;
    }
    if (strcmp(cmd, "left") == 0) {
        BodyTwist tw{0.0f, kDefLatVel, 0.0f};
        startGait(g_gait.type(), &tw);
        return;
    }
    if (strcmp(cmd, "right") == 0) {
        BodyTwist tw{0.0f, -kDefLatVel, 0.0f};
        startGait(g_gait.type(), &tw);
        return;
    }
    if (strcmp(cmd, "turnl") == 0) {
        BodyTwist tw{0.0f, 0.0f, kDefYawVel};
        startGait(g_gait.type(), &tw);
        return;
    }
    if (strcmp(cmd, "turnr") == 0) {
        BodyTwist tw{0.0f, 0.0f, -kDefYawVel};
        startGait(g_gait.type(), &tw);
        return;
    }
    if (strcmp(cmd, "vel") == 0) {
        char* vx_tok = strtok(nullptr, " \t");
        char* vy_tok = strtok(nullptr, " \t");
        char* wz_tok = strtok(nullptr, " \t");
        if (vx_tok == nullptr || vy_tok == nullptr || wz_tok == nullptr) {
            Serial.println(F("[ERR] Usage: vel <vx_mm_s> <vy_mm_s> <wz_deg_s>"));
            return;
        }
        BodyTwist tw{
            static_cast<float>(atof(vx_tok)) * 0.001f,
            static_cast<float>(atof(vy_tok)) * 0.001f,
            static_cast<float>(atof(wz_tok)) * kDegToRad,
        };
        startGait(g_gait.type(), &tw);
        return;
    }

    if (strcmp(cmd, "ik") == 0) {
        exitSpecialMode(false);
        uint8_t leg = 0;
        char* leg_tok = strtok(nullptr, " \t");
        char* x_tok = strtok(nullptr, " \t");
        char* y_tok = strtok(nullptr, " \t");
        char* z_tok = strtok(nullptr, " \t");
        if (!parseLeg(leg_tok, leg) || x_tok == nullptr || y_tok == nullptr || z_tok == nullptr) {
            Serial.println(F("[ERR] Usage: ik <leg 1-4|fl..rr> <x_mm> <y_mm> <z_mm>"));
            return;
        }
        Vec3 target_local{
            static_cast<float>(atof(x_tok)) * 0.001f,
            static_cast<float>(atof(y_tok)) * 0.001f,
            static_cast<float>(atof(z_tok)) * 0.001f,
        };
        JointAngles q;
        bool ok = LegKinematics::solveLocalIk(target_local, g_geom, q);
        if (!ok) {
            Serial.println(F("[WARN] Target outside leg workspace; projected to nearest boundary."));
        }
        const JointCalCfg& c0 = ServoCalibration::kJointCal[leg][0];
        const JointCalCfg& c1 = ServoCalibration::kJointCal[leg][1];
        const JointCalCfg& c2 = ServoCalibration::kJointCal[leg][2];
        applyPulseAndLog(leg, 0, degToUs(c0, q.q1_deg, false));
        applyPulseAndLog(leg, 1, degToUs(c1, q.q2_deg, false));
        applyPulseAndLog(leg, 2, degToUs(c2, q.q3_deg, false));
        return;
    }

    if (strcmp(cmd, "spread") == 0 || strcmp(cmd, "fold") == 0 || strcmp(cmd, "open") == 0) {
        char* arg = strtok(nullptr, " \t");
        if (arg == nullptr) {
            if (g_mode == CliMode::Spread && g_spread_leg < 0) {
                exitSpecialMode(true);
            } else {
                startSpread(-1);
            }
        } else if (strcmp(arg, "all") == 0 || strcmp(arg, "on") == 0) {
            startSpread(-1);
        } else if (strcmp(arg, "off") == 0 || strcmp(arg, "0") == 0) {
            exitSpecialMode(true);
        } else {
            uint8_t leg = 0;
            if (parseLeg(arg, leg)) {
                startSpread(static_cast<int8_t>(leg));
            }
        }
        return;
    }

    if (strcmp(cmd, "stop") == 0) {
        exitSpecialMode(true);
        return;
    }

    if (strcmp(cmd, "unclamp") == 0 || strcmp(cmd, "clamp") == 0) {
        bool want_unclamp = (cmd[0] == 'u');
        char* arg1 = strtok(nullptr, " \t");
        if (arg1 == nullptr) {
            setJointUnclamped(g_sel_leg, g_sel_joint, want_unclamp);
            return;
        }
        if (strcmp(arg1, "all") == 0) {
            setAllUnclamped(want_unclamp);
            return;
        }
        uint8_t leg = 0;
        uint8_t joint = 0;
        char* arg2 = strtok(nullptr, " \t");
        if (parseLeg(arg1, leg) && parseJoint(arg2, joint)) {
            setJointUnclamped(leg, joint, want_unclamp);
        }
        return;
    }

    if (strcmp(cmd, "sel") == 0) {
        exitSpecialMode(false);
        uint8_t leg = 0;
        uint8_t joint = 0;
        char* leg_tok = strtok(nullptr, " \t");
        char* joint_tok = strtok(nullptr, " \t");
        if (parseLeg(leg_tok, leg) && parseJoint(joint_tok, joint)) {
            g_sel_leg = leg;
            g_sel_joint = joint;
            Serial.print(F("[SEL] "));
            printJointState(leg, joint);
        }
        return;
    }

    if (strcmp(cmd, "a") == 0 || strcmp(cmd, "ang") == 0) {
        exitSpecialMode(false);
        uint8_t leg = 0;
        uint8_t joint = 0;
        char* leg_tok = strtok(nullptr, " \t");
        char* joint_tok = strtok(nullptr, " \t");
        char* deg_tok = strtok(nullptr, " \t");
        if (!parseLeg(leg_tok, leg) || !parseJoint(joint_tok, joint) || deg_tok == nullptr) {
            Serial.println(F("[ERR] Usage: a <leg 1-4|fl..rr> <joint 1-3> <deg>"));
            return;
        }
        const JointCalCfg& cal = ServoCalibration::kJointCal[leg][joint];
        float req_deg = static_cast<float>(atof(deg_tok));
        uint16_t req_us = degToUs(cal, req_deg, false);
        applyPulseAndLog(leg, joint, req_us);
        return;
    }

    if (strcmp(cmd, "s") == 0 || strcmp(cmd, "set") == 0) {
        exitSpecialMode(false);
        uint8_t leg = 0;
        uint8_t joint = 0;
        char* leg_tok = strtok(nullptr, " \t");
        char* joint_tok = strtok(nullptr, " \t");
        char* us_tok = strtok(nullptr, " \t");
        if (!parseLeg(leg_tok, leg) || !parseJoint(joint_tok, joint) || us_tok == nullptr) {
            Serial.println(F("[ERR] Usage: s <leg 1-4|fl..rr> <joint 1-3> <pulse_us>"));
            return;
        }
        long req_us = atol(us_tok);
        if (req_us < 0) {
            req_us = 0;
        }
        applyPulseAndLog(leg, joint, static_cast<uint16_t>(req_us));
        return;
    }

    if (strcmp(cmd, "zero") == 0) {
        exitSpecialMode(false);
        char* leg_tok = strtok(nullptr, " \t");
        if (leg_tok == nullptr) {
            moveAllZero();
            return;
        }
        uint8_t leg = 0;
        if (!parseLeg(leg_tok, leg)) {
            return;
        }
        char* joint_tok = strtok(nullptr, " \t");
        if (joint_tok == nullptr) {
            moveLegZero(leg);
            return;
        }
        uint8_t joint = 0;
        if (parseJoint(joint_tok, joint)) {
            const JointCalCfg& cal = ServoCalibration::kJointCal[leg][joint];
            applyPulseAndLog(leg, joint, degToUs(cal, 0.0f, false));
        }
        return;
    }

    if (strcmp(cmd, "n") == 0 || strcmp(cmd, "neutral") == 0) {
        exitSpecialMode(false);
        char* leg_tok = strtok(nullptr, " \t");
        if (leg_tok == nullptr) {
            moveAllStand();
            return;
        }
        uint8_t leg = 0;
        if (!parseLeg(leg_tok, leg)) {
            return;
        }
        char* joint_tok = strtok(nullptr, " \t");
        if (joint_tok == nullptr) {
            moveLegStand(leg);
            return;
        }
        uint8_t joint = 0;
        if (parseJoint(joint_tok, joint)) {
            const JointCalCfg& cal = ServoCalibration::kJointCal[leg][joint];
            applyPulseAndLog(leg, joint, degToUs(cal, cal.stand_deg, false));
        }
        return;
    }

    if (strcmp(cmd, "off") == 0) {
        exitSpecialMode(false);
        char* leg_tok = strtok(nullptr, " \t");
        if (leg_tok == nullptr) {
            g_servos.setAllOff();
            Serial.println(F("[OFF] All 12 servos relaxed."));
            return;
        }
        uint8_t leg = 0;
        if (!parseLeg(leg_tok, leg)) {
            return;
        }
        char* joint_tok = strtok(nullptr, " \t");
        if (joint_tok == nullptr) {
            for (uint8_t j = 0; j < HardwareCfg::kJointCount; ++j) {
                g_servos.setChannelOff(ServoCalibration::kJointCal[leg][j].channel);
                Serial.print(F("[OFF] "));
                printJointState(leg, j);
            }
            return;
        }
        uint8_t joint = 0;
        if (parseJoint(joint_tok, joint)) {
            g_servos.setChannelOff(ServoCalibration::kJointCal[leg][joint].channel);
            Serial.print(F("[OFF] "));
            printJointState(leg, joint);
        }
        return;
    }

    Serial.print(F("[ERR] Unknown command '"));
    Serial.print(cmd);
    Serial.println(F("' (type '?' for help)"));
}

void nudgeSelectedLive(int16_t delta_us) {
    const JointCalCfg& cal = ServoCalibration::kJointCal[g_sel_leg][g_sel_joint];
    bool unclamped = g_unclamped[g_sel_leg][g_sel_joint];
    int32_t next_us = static_cast<int32_t>(g_servos.pulseUs(cal.channel)) + delta_us;
    if (next_us < 0) {
        next_us = 0;
    }
    if (!unclamped) {
        if (next_us < static_cast<int32_t>(cal.min_us)) {
            next_us = cal.min_us;
        } else if (next_us > static_cast<int32_t>(cal.max_us)) {
            next_us = cal.max_us;
        }
    }

    uint16_t applied = 0;
    if (!g_servos.setPulseUs(cal.channel, static_cast<uint16_t>(next_us), &applied, !unclamped)) {
        return;
    }

    // Update cleanly in-place on a single line so holding Up/Down never floods the console.
    Serial.print(F("\r\033[K[FINE] Leg "));
    Serial.print(g_sel_leg + 1);
    Serial.print(F(" ("));
    Serial.print(kLegNames[g_sel_leg]);
    Serial.print(F(") "));
    Serial.print(kJointNames[g_sel_joint]);
    Serial.print(F(" [CH"));
    if (cal.channel < 10) {
        Serial.print('0');
    }
    Serial.print(cal.channel);
    Serial.print(F("] -> "));
    Serial.print(applied);
    Serial.print(F(" us ("));
    Serial.print(usToDeg(cal, applied), 1);
    Serial.print(F(" deg)"));
    if (unclamped) {
        Serial.print(F(" [UNCLAMPED]"));
    } else if (applied == cal.min_us || applied == cal.max_us) {
        Serial.print(F(" [LIMIT]"));
    }
    g_inline_line = true;
}

void finishInlineLine() {
    if (g_inline_line) {
        Serial.println();
        g_inline_line = false;
    }
}

void pollSerial() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());

        // Decode ANSI arrow sequences (ESC [ A = Up, ESC [ B = Down).
        if (g_esc == EscState::GotEsc) {
            g_esc = (c == '[') ? EscState::GotBracket : EscState::None;
            continue;
        }
        if (g_esc == EscState::GotBracket) {
            g_esc = EscState::None;
            if (c == 'A') {
                if (g_mode == CliMode::Gait) {
                    adjustGaitSpeed(-static_cast<int16_t>(ServoCalibration::kGaitStepMs));
                } else if (g_mode == CliMode::Spread) {
                    nudgeSpread(kSpreadStepPct);
                } else {
                    nudgeSelectedLive(1);
                }
            } else if (c == 'B') {
                if (g_mode == CliMode::Gait) {
                    adjustGaitSpeed(static_cast<int16_t>(ServoCalibration::kGaitStepMs));
                } else if (g_mode == CliMode::Spread) {
                    nudgeSpread(-kSpreadStepPct);
                } else {
                    nudgeSelectedLive(-1);
                }
            }
            continue;
        }
        if (c == 0x1B) {
            g_esc = EscState::GotEsc;
            continue;
        }

        if (c == '\r' || c == '\n') {
            finishInlineLine();
            if (g_line_len > 0) {
                Serial.println();
                g_line[g_line_len] = '\0';
                processLine(g_line);
                g_line_len = 0;
            }
            continue;
        }
        if (c == '\b' || c == 0x7F) {
            if (g_line_len > 0) {
                --g_line_len;
                Serial.print(F("\b \b"));
            }
            continue;
        }
        if (c < 0x20 || c > 0x7E) {
            continue;
        }
        if (g_line_len < (kLineMax - 1)) {
            finishInlineLine();
            g_line[g_line_len++] = c;
            Serial.write(c);
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(HardwareCfg::kSerialBaud);
    delay(200);
    Serial.println();
    Serial.println(F("Spider Quadruped — UNO PCA9685 4-Leg Calibration CLI"));

    Wire.begin();
    Wire.setClock(HardwareCfg::kI2cFreq);
#if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(3000, true);
#endif

    g_scan = I2cScanner::scanBus(Wire);
    I2cScanner::printReport(g_scan, Serial);

    if (!g_scan.contains(HardwareCfg::kPcaAddr)) {
        Serial.print(F("[ERROR] PCA9685 not found at 0x"));
        Serial.println(HardwareCfg::kPcaAddr, HEX);
        Serial.println(F("Check PCA9685 VCC (UNO 5V), GND, SDA (A4), SCL (A5)."));
        return;
    }

    if (!g_servos.init()) {
        Serial.println(F("[ERROR] PCA9685 init failed."));
        return;
    }

    GaitCfg gait_cfg;
    gait_cfg.geom = g_geom;
    gait_cfg.mounts[0] = LegMount{{ ServoCalibration::kBodyHxM,  ServoCalibration::kBodyHyM, 0.0f},  kHalfPi};  // FL
    gait_cfg.mounts[1] = LegMount{{-ServoCalibration::kBodyHxM,  ServoCalibration::kBodyHyM, 0.0f},  kHalfPi};  // RL
    gait_cfg.mounts[2] = LegMount{{ ServoCalibration::kBodyHxM, -ServoCalibration::kBodyHyM, 0.0f}, -kHalfPi};  // FR
    gait_cfg.mounts[3] = LegMount{{-ServoCalibration::kBodyHxM, -ServoCalibration::kBodyHyM, 0.0f}, -kHalfPi};  // RR
    gait_cfg.stance_r = ServoCalibration::kStanceRM;
    gait_cfg.stance_z = ServoCalibration::kStanceZM;
    gait_cfg.step_h = ServoCalibration::kStepHM;
    gait_cfg.sway_amp = ServoCalibration::kCrawlSwayM;
    g_gait.init(gait_cfg);
    g_gait.setPeriodMs(ServoCalibration::kGaitDefMs);

    Serial.print(F("[OK] PCA9685 initialized at 0x"));
    Serial.println(g_servos.address(), HEX);

    moveAllStand();
    printMenu();
}

void loop() {
    if (!g_servos.isReady()) {
        return;
    }
    pollSerial();
    updateGait(millis());
}
