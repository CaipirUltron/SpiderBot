#include <Arduino.h>
#include <Wire.h>
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "config/HardwareCfg.hpp"
#include "config/ServoCalibration.hpp"
#include "drivers/ServoDriver.hpp"
#include "utils/I2cScanner.hpp"

namespace {

constexpr uint8_t kLineMax = 48;
constexpr uint32_t kGaitPeriodMs = 4000UL;  // 1.0 s per leg in 4-beat crawl
constexpr uint32_t kGaitStepMs = 20UL;      // 50 Hz smooth update
constexpr float kPi = 3.14159265f;
constexpr float kAmpBodyUs = 120.0f;
constexpr float kAmpLiftUs = 140.0f;
constexpr float kAmpTibiaUs = 80.0f;

// 4-beat crawl phase offsets (0..1): FL -> RR -> FR -> RL (1 leg lifts at a time).
constexpr float kLegPhase[HardwareCfg::kLegCount] = {0.00f, 0.50f, 0.75f, 0.25f};
// Mirror yaw sweep between left legs (FL, RL) and right legs (FR, RR).
constexpr float kLegSideSign[HardwareCfg::kLegCount] = {1.0f, -1.0f, 1.0f, -1.0f};

enum class EscState : uint8_t {
    None,
    GotEsc,
    GotBracket,
};

const char* const kLegNames[HardwareCfg::kLegCount] = {"FL", "FR", "RL", "RR"};
const char* const kJointNames[HardwareCfg::kJointCount] = {"J1 Body ", "J2 Coxa ", "J3 Tibia"};

ServoDriver g_servos(ServoCfg{}, Wire);
I2cScanResult g_scan;

char g_line[kLineMax] = {};
uint8_t g_line_len = 0;
uint8_t g_sel_leg = 0;
uint8_t g_sel_joint = 0;
EscState g_esc = EscState::None;
bool g_inline_line = false;
bool g_unclamped[HardwareCfg::kLegCount][HardwareCfg::kJointCount] = {};
bool g_gait_active = false;
uint32_t g_gait_start_ms = 0;
uint32_t g_gait_tick_ms = 0;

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
        Serial.print(g_servos.pulseUs(ch));
        Serial.print(F(" us"));
    }
    Serial.print(F("  (lim: "));
    Serial.print(cal.min_us);
    Serial.print(F(".."));
    Serial.print(cal.max_us);
    Serial.print(F(", mid: "));
    Serial.print(cal.neutral_us);
    Serial.print(')');
    if (g_unclamped[leg_idx][joint_idx]) {
        Serial.print(F(" [UNCLAMPED]"));
    }
    Serial.println();
}

void printMenu() {
    Serial.println(F("=== Spider Leg Calibration CLI (50 Hz, pulses in us) ==="));
    Serial.println(F("  PCA 4x4 Map: L1(FL)=0..2  L2(FR)=4..6  L3(RL)=8..10  L4(RR)=12..14"));
    Serial.println(F("  s <leg> <j> <us>    Set pulse (leg: 1-4 or fl/fr/rl/rr, j: 1-3, us in YAML lim)"));
    Serial.println(F("                      Example: 's 1 2 1650' or 's fl 2 1650'"));
    Serial.println(F("  sel <leg> <j>       Select joint for +/- or arrow nudging (e.g. 'sel 1 2')"));
    Serial.println(F("  Up / Down arrows    Live fine nudge selected joint by +1 / -1 us (no Enter)"));
    Serial.println(F("  +<us> / -<us>       Coarse nudge selected joint (e.g. '+25', '-50')"));
    Serial.println(F("  n [leg [j]]         Standing neutral (YAML neutral_us): all 12, leg, or joint"));
    Serial.println(F("  off [leg [j]]       Relax PWM: all 12, one leg, or one joint"));
    Serial.println(F("  gait [on|off]       Toggle slow 4-beat crawl demo gait ('stop' halts)"));
    Serial.println(F("  unclamp [leg j|all] Unclamp selected joint (or specific joint / all)"));
    Serial.println(F("  clamp [leg j|all]   Re-enable limits on selected joint (or specific / all)"));
    Serial.println(F("  p                   Print all 4 legs / 12 joints"));
    Serial.println(F("  ?                   Print this menu"));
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

void centerLeg(uint8_t leg_idx) {
    for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
        const JointCalCfg& cal = ServoCalibration::kJointCal[leg_idx][joint];
        g_servos.setPulseUs(cal.channel, cal.neutral_us);
    }
    for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
        Serial.print(F("  "));
        printJointState(leg_idx, joint);
    }
}

void centerAll() {
    Serial.println(F("[INIT] Moving all 4 legs to calibrated standing neutral..."));
    for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
        for (uint8_t joint = 0; joint < HardwareCfg::kJointCount; ++joint) {
            const JointCalCfg& cal = ServoCalibration::kJointCal[leg][joint];
            g_servos.setPulseUs(cal.channel, cal.neutral_us);
        }
    }
    printAllStatus();
    Serial.println(F("[OK] All 12 servos at calibrated standing neutral."));
}

bool parseLeg(const char* tok, uint8_t& leg_out) {
    if (tok == nullptr) {
        return false;
    }
    if (strcmp(tok, "fl") == 0 || strcmp(tok, "1") == 0) {
        leg_out = 0;
        return true;
    }
    if (strcmp(tok, "fr") == 0 || strcmp(tok, "2") == 0) {
        leg_out = 1;
        return true;
    }
    if (strcmp(tok, "rl") == 0 || strcmp(tok, "3") == 0) {
        leg_out = 2;
        return true;
    }
    if (strcmp(tok, "rr") == 0 || strcmp(tok, "4") == 0) {
        leg_out = 3;
        return true;
    }
    Serial.println(F("[ERR] Leg must be 1..4 or fl/fr/rl/rr."));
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

void stopGait(bool return_neutral) {
    if (!g_gait_active) {
        return;
    }
    g_gait_active = false;
    Serial.println(F("[GAIT] Stopped."));
    if (return_neutral) {
        centerAll();
    }
}

void startGait() {
    g_gait_active = true;
    g_gait_start_ms = millis();
    g_gait_tick_ms = 0;
    Serial.println(F("[GAIT] Slow 4-beat crawl started (type 'stop', 'gait', 'n', or 'off' to halt)."));
}

void updateGait(uint32_t now_ms) {
    if (!g_gait_active) {
        return;
    }
    if (g_gait_tick_ms != 0 && (now_ms - g_gait_tick_ms) < kGaitStepMs) {
        return;
    }
    g_gait_tick_ms = now_ms;

    // Normalized global phase u in [0, 1).
    float global_u = static_cast<float>((now_ms - g_gait_start_ms) % kGaitPeriodMs)
                     / static_cast<float>(kGaitPeriodMs);

    for (uint8_t leg = 0; leg < HardwareCfg::kLegCount; ++leg) {
        float u = global_u + kLegPhase[leg];
        if (u >= 1.0f) {
            u -= 1.0f;
        }

        // First 25% of cycle = swing (lift & sweep forward); remaining 75% = stance (push back).
        float yaw_norm = 0.0f;
        float lift_norm = 0.0f;
        if (u < 0.25f) {
            float s = u / 0.25f;
            yaw_norm = -cosf(kPi * s);       // smooth -1 -> +1 forward sweep
            lift_norm = sinf(kPi * s);       // smooth 0 -> 1 -> 0 lift arc
        } else {
            float s = (u - 0.25f) / 0.75f;
            yaw_norm = 1.0f - 2.0f * s;      // steady +1 -> -1 stance push
            lift_norm = 0.0f;
        }

        const JointCalCfg& c_body = ServoCalibration::kJointCal[leg][0];
        const JointCalCfg& c_coxa = ServoCalibration::kJointCal[leg][1];
        const JointCalCfg& c_tibia = ServoCalibration::kJointCal[leg][2];

        float body_us = static_cast<float>(c_body.neutral_us)
                        + kLegSideSign[leg] * static_cast<float>(c_body.dir_sign) * kAmpBodyUs * yaw_norm;
        float coxa_us = static_cast<float>(c_coxa.neutral_us)
                        - static_cast<float>(c_coxa.dir_sign) * kAmpLiftUs * lift_norm;
        float tibia_us = static_cast<float>(c_tibia.neutral_us)
                         - static_cast<float>(c_tibia.dir_sign) * kAmpTibiaUs * lift_norm;

        uint16_t targets[HardwareCfg::kJointCount] = {
            static_cast<uint16_t>(constrain(static_cast<int32_t>(body_us), c_body.min_us, c_body.max_us)),
            static_cast<uint16_t>(constrain(static_cast<int32_t>(coxa_us), c_coxa.min_us, c_coxa.max_us)),
            static_cast<uint16_t>(constrain(static_cast<int32_t>(tibia_us), c_tibia.min_us, c_tibia.max_us)),
        };

        for (uint8_t j = 0; j < HardwareCfg::kJointCount; ++j) {
            const JointCalCfg& cal = ServoCalibration::kJointCal[leg][j];
            g_servos.setPulseUs(cal.channel, targets[j], nullptr, true);
        }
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
        stopGait(false);
        uint8_t ch = ServoCalibration::kJointCal[g_sel_leg][g_sel_joint].channel;
        int delta = atoi(cmd);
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
            if (g_gait_active) {
                stopGait(true);
            } else {
                startGait();
            }
        } else if (strcmp(arg, "on") == 0 || strcmp(arg, "1") == 0) {
            startGait();
        } else if (strcmp(arg, "off") == 0 || strcmp(arg, "0") == 0) {
            stopGait(true);
        } else {
            Serial.println(F("[ERR] Usage: gait [on|off]"));
        }
        return;
    }

    if (strcmp(cmd, "stop") == 0) {
        stopGait(true);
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

    if (strcmp(cmd, "s") == 0 || strcmp(cmd, "set") == 0) {
        stopGait(false);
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

    if (strcmp(cmd, "n") == 0 || strcmp(cmd, "neutral") == 0) {
        stopGait(false);
        char* leg_tok = strtok(nullptr, " \t");
        if (leg_tok == nullptr) {
            centerAll();
            return;
        }
        uint8_t leg = 0;
        if (!parseLeg(leg_tok, leg)) {
            return;
        }
        char* joint_tok = strtok(nullptr, " \t");
        if (joint_tok == nullptr) {
            centerLeg(leg);
            return;
        }
        uint8_t joint = 0;
        if (parseJoint(joint_tok, joint)) {
            applyPulseAndLog(leg, joint, ServoCalibration::kJointCal[leg][joint].neutral_us);
        }
        return;
    }

    if (strcmp(cmd, "off") == 0) {
        stopGait(false);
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
    stopGait(false);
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
    Serial.print(F(" us"));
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

        // Decode ANSI arrow sequences (ESC [ A = Up -> +1 us, ESC [ B = Down -> -1 us).
        if (g_esc == EscState::GotEsc) {
            g_esc = (c == '[') ? EscState::GotBracket : EscState::None;
            continue;
        }
        if (g_esc == EscState::GotBracket) {
            g_esc = EscState::None;
            if (c == 'A') {
                nudgeSelectedLive(1);
            } else if (c == 'B') {
                nudgeSelectedLive(-1);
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
        // Handle Backspace (0x08) and Delete (0x7F) from terminal emulators.
        if (c == '\b' || c == 0x7F) {
            if (g_line_len > 0) {
                --g_line_len;
                Serial.print(F("\b \b"));
            }
            continue;
        }
        // Ignore stray control bytes so commands stay clean.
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

    Serial.print(F("[OK] PCA9685 initialized at 0x"));
    Serial.println(g_servos.address(), HEX);

    centerAll();
    printMenu();
}

void loop() {
    if (!g_servos.isReady()) {
        return;
    }
    pollSerial();
    updateGait(millis());
}
