#include <Arduino.h>
#include <Wire.h>
#include <ctype.h>
#include <stdint.h>

#include "config/HardwareCfg.hpp"
#include "config/OledFaceConfig.hpp"
#include "core/FaceRig.hpp"
#include "drivers/DisplayDriver.hpp"
#include "utils/I2cScanner.hpp"

namespace {

constexpr uint8_t kSlideCount = 5;
constexpr uint8_t kEyesSlide = 4;
constexpr uint8_t kBoxSize = 12;

constexpr int8_t kEyeStep = 30;
constexpr int8_t kHeightStep = 10;
constexpr int8_t kGazeStep = 30;
constexpr int8_t kSizeStep = 4;
constexpr int8_t kLidStep = 10;
constexpr int8_t kTiltStep = 20;

DisplayDriver g_display(DisplayCfg{}, Wire);
FaceRig g_rig;
I2cScanResult g_scan;

bool g_auto_cycle = false;
uint8_t g_eye_mask = 0x0F;  // Rig Studio selection mask: bit 0=Outer-L .. bit 3=Outer-R

uint8_t g_slide = kEyesSlide;
uint8_t g_frame = 0;
uint32_t g_slide_ms = 0;
uint32_t g_frame_ms = 0;

int16_t g_box_x = 10;
int16_t g_box_y = 24;
int8_t g_vel_x = 3;
int8_t g_vel_y = 2;

uint8_t pickOledAddr(const I2cScanResult& res) {
    if (res.contains(HardwareCfg::kOledAddr)) {
        return HardwareCfg::kOledAddr;
    }
    if (res.contains(HardwareCfg::kOledAltAddr)) {
        return HardwareCfg::kOledAltAddr;
    }
    return HardwareCfg::kOledAddr;
}

void stepBox() {
    constexpr int16_t kMinX = 2;
    constexpr int16_t kMaxX = HardwareCfg::kOledWidth - kBoxSize - 2;
    constexpr int16_t kMinY = 18;
    constexpr int16_t kMaxY = HardwareCfg::kOledHeight - kBoxSize - 2;

    g_box_x += g_vel_x;
    g_box_y += g_vel_y;

    if (g_box_x <= kMinX || g_box_x >= kMaxX) {
        g_vel_x = -g_vel_x;
        g_box_x = constrain(g_box_x, kMinX, kMaxX);
    }
    if (g_box_y <= kMinY || g_box_y >= kMaxY) {
        g_vel_y = -g_vel_y;
        g_box_y = constrain(g_box_y, kMinY, kMaxY);
    }
}

void printNormalMenu() {
    Serial.println(F("=== Normal Mode (single key, no Enter) ==="));
    Serial.println(F("  [e] Eyes Auto   [a] 5-Slide Demo   [0-4] Hold Slide   [m] Rig Studio"));
    Serial.println(F("  Emotions: [n] Neutral  [h] Happy  [o] Surprised  [q] Suspicious  [g] Angry"));
    Serial.println(F("            [s] Sad  [u] Confused  [x] Excited  [z] Crazy  [f] Focused  [y] Sleepy  [b] Blink"));
    Serial.println(F("  Gaze (independent): [i] Up  [k] Down  [j] Left  [l] Right  [c] Center"));
}

void printRigMenu() {
    Serial.println(F("=== Rig Studio Mode (manual per-eye control) ==="));
    Serial.println(F("  Select: [1] Out-L [2] In-L [3] In-R [4] Out-R [5] All [6] Left [7] Right"));
    Serial.println(F("  EyeBox: [t/g/f/h] Move   [r] Center   [[/]] Height   [v] Sparkle"));
    Serial.println(F("  Pupil:  [w/s/a/d] Move   [c] Center   [+/-] Size"));
    Serial.println(F("  TopLid: [u/j] Close/Open   [i/k] Tilt In/Out"));
    Serial.println(F("  BotLid: [o/l] Close/Open   [,/.] Tilt In/Out"));
    Serial.println(F("  Tools:  [p] Print Values   [0] Reset Selected   [b] Blink   [m] Exit"));
}

void printRigSnapshot() {
    Serial.println(F("--- FaceState (edx, edy, h, px, py, scale, topC, topT, botC, botT, spk) ---"));
    const FaceState& face = g_rig.target();
    for (uint8_t idx = 0; idx < 4; ++idx) {
        const EyeState& e = face.eyes[idx];
        Serial.print(F("  Eye "));
        Serial.print(idx + 1);
        Serial.print(F(": {"));
        Serial.print(e.eye_dx);
        Serial.print(F(", "));
        Serial.print(e.eye_dy);
        Serial.print(F(", "));
        Serial.print(e.height_scale);
        Serial.print(F(", "));
        Serial.print(e.pupil_x);
        Serial.print(F(", "));
        Serial.print(e.pupil_y);
        Serial.print(F(", "));
        Serial.print(e.pupil_scale);
        Serial.print(F(", "));
        Serial.print(e.top_close);
        Serial.print(F(", "));
        Serial.print(e.top_tilt);
        Serial.print(F(", "));
        Serial.print(e.bot_close);
        Serial.print(F(", "));
        Serial.print(e.bot_tilt);
        Serial.print(F(", "));
        Serial.print(e.sparkle);
        Serial.println(F("}"));
    }
}

void logSlide(uint8_t slide_idx) {
    Serial.print(F("[OLED] Slide "));
    Serial.print(slide_idx);
    Serial.print(F(": "));
    switch (slide_idx) {
        case 0:
            Serial.println(F("I2C Scan Summary"));
            break;
        case 1:
            Serial.println(F("Adafruit GFX Shapes"));
            break;
        case 2:
            Serial.println(F("Typography & Uptime"));
            break;
        case 3:
            Serial.println(F("Bouncing Box Animation"));
            break;
        default:
            Serial.println(F("Spider Eyes (4-Eye FaceRig)"));
            break;
    }
}

void renderSlide(uint32_t now_ms) {
    if (g_rig.isManual() || g_slide == kEyesSlide) {
        g_rig.update();
        g_display.drawFace(g_rig.current(), g_rig.blinkLevel());
        return;
    }

    switch (g_slide) {
        case 0:
            g_display.drawScanSummary(g_scan);
            break;
        case 1:
            g_display.drawShapesDemo(g_frame++);
            break;
        case 2:
            g_display.drawTextDemo(now_ms / 1000UL);
            break;
        default:
            stepBox();
            g_display.drawBouncingBox(g_box_x, g_box_y, kBoxSize);
            break;
    }
}

void holdEyeMood(EyeMood mood, const __FlashStringHelper* label) {
    g_auto_cycle = false;
    g_slide = kEyesSlide;
    g_rig.setMood(mood);

    Serial.print(F("[CMD] Eyes: "));
    Serial.println(label);
}

void applyRigDelta(
    int8_t d_ex,
    int8_t d_ey,
    int8_t d_h,
    int8_t dx,
    int8_t dy,
    int8_t d_scale,
    int8_t d_top_c,
    int8_t d_top_t,
    int8_t d_bot_c,
    int8_t d_bot_t
) {
    for (uint8_t idx = 0; idx < 4; ++idx) {
        if ((g_eye_mask & (1U << idx)) == 0) {
            continue;
        }
        EyeState e = g_rig.target().eyes[idx];
        e.eye_dx = static_cast<int8_t>(constrain(static_cast<int16_t>(e.eye_dx) + d_ex, -100, 100));
        e.eye_dy = static_cast<int8_t>(constrain(static_cast<int16_t>(e.eye_dy) + d_ey, -100, 100));
        e.height_scale = static_cast<uint8_t>(constrain(static_cast<int16_t>(e.height_scale) + d_h, 15, 145));
        e.pupil_x = static_cast<int8_t>(constrain(static_cast<int16_t>(e.pupil_x) + dx, -100, 100));
        e.pupil_y = static_cast<int8_t>(constrain(static_cast<int16_t>(e.pupil_y) + dy, -100, 100));
        e.pupil_scale = static_cast<uint8_t>(constrain(static_cast<int16_t>(e.pupil_scale) + d_scale, 15, 65));
        e.top_close = static_cast<uint8_t>(constrain(static_cast<int16_t>(e.top_close) + d_top_c, 0, 100));
        e.top_tilt = static_cast<int8_t>(constrain(static_cast<int16_t>(e.top_tilt) + d_top_t, -100, 100));
        e.bot_close = static_cast<uint8_t>(constrain(static_cast<int16_t>(e.bot_close) + d_bot_c, 0, 100));
        e.bot_tilt = static_cast<int8_t>(constrain(static_cast<int16_t>(e.bot_tilt) + d_bot_t, -100, 100));
        g_rig.setEye(idx, e);
    }
}

bool handleRigKey(char key) {
    switch (key) {
        case 'm':
            g_rig.setManualMode(false);
            Serial.println(F("[RIG] Exited Rig Studio Mode"));
            printNormalMenu();
            return true;
        case '1':
        case '2':
        case '3':
        case '4':
            g_eye_mask = static_cast<uint8_t>(1U << (key - '1'));
            Serial.print(F("[RIG] Selected Eye "));
            Serial.println(key);
            return false;
        case '5':
            g_eye_mask = 0x0F;
            Serial.println(F("[RIG] Selected All 4 Eyes"));
            return false;
        case '6':
            g_eye_mask = 0x03;
            Serial.println(F("[RIG] Selected Left Pair (1,2)"));
            return false;
        case '7':
            g_eye_mask = 0x0C;
            Serial.println(F("[RIG] Selected Right Pair (3,4)"));
            return false;
        case 't':
            applyRigDelta(0, -kEyeStep, 0, 0, 0, 0, 0, 0, 0, 0);
            return true;
        case 'g':
            applyRigDelta(0, kEyeStep, 0, 0, 0, 0, 0, 0, 0, 0);
            return true;
        case 'f':
            applyRigDelta(-kEyeStep, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            return true;
        case 'h':
            applyRigDelta(kEyeStep, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            return true;
        case '[':
            applyRigDelta(0, 0, -kHeightStep, 0, 0, 0, 0, 0, 0, 0);
            return true;
        case ']':
            applyRigDelta(0, 0, kHeightStep, 0, 0, 0, 0, 0, 0, 0);
            return true;
        case 'r':
            for (uint8_t idx = 0; idx < 4; ++idx) {
                if (g_eye_mask & (1U << idx)) {
                    EyeState e = g_rig.target().eyes[idx];
                    e.eye_dx = 0;
                    e.eye_dy = 0;
                    e.height_scale = 100;
                    g_rig.setEye(idx, e);
                }
            }
            return true;
        case 'v':
            for (uint8_t idx = 0; idx < 4; ++idx) {
                if (g_eye_mask & (1U << idx)) {
                    EyeState e = g_rig.target().eyes[idx];
                    e.sparkle = (e.sparkle < 20) ? 30 : ((e.sparkle < 80) ? 100 : 0);
                    g_rig.setEye(idx, e);
                }
            }
            return true;
        case 'w':
            applyRigDelta(0, 0, 0, 0, -kGazeStep, 0, 0, 0, 0, 0);
            return true;
        case 's':
            applyRigDelta(0, 0, 0, 0, kGazeStep, 0, 0, 0, 0, 0);
            return true;
        case 'a':
            applyRigDelta(0, 0, 0, -kGazeStep, 0, 0, 0, 0, 0, 0);
            return true;
        case 'd':
            applyRigDelta(0, 0, 0, kGazeStep, 0, 0, 0, 0, 0, 0);
            return true;
        case 'c':
            for (uint8_t idx = 0; idx < 4; ++idx) {
                if (g_eye_mask & (1U << idx)) {
                    EyeState e = g_rig.target().eyes[idx];
                    e.pupil_x = 0;
                    e.pupil_y = 0;
                    g_rig.setEye(idx, e);
                }
            }
            return true;
        case '+':
        case '=':
            applyRigDelta(0, 0, 0, 0, 0, kSizeStep, 0, 0, 0, 0);
            return true;
        case '-':
            applyRigDelta(0, 0, 0, 0, 0, -kSizeStep, 0, 0, 0, 0);
            return true;
        case 'u':
            applyRigDelta(0, 0, 0, 0, 0, 0, kLidStep, 0, 0, 0);
            return true;
        case 'j':
            applyRigDelta(0, 0, 0, 0, 0, 0, -kLidStep, 0, 0, 0);
            return true;
        case 'i':
            applyRigDelta(0, 0, 0, 0, 0, 0, 0, kTiltStep, 0, 0);
            return true;
        case 'k':
            applyRigDelta(0, 0, 0, 0, 0, 0, 0, -kTiltStep, 0, 0);
            return true;
        case 'o':
            applyRigDelta(0, 0, 0, 0, 0, 0, 0, 0, kLidStep, 0);
            return true;
        case 'l':
            applyRigDelta(0, 0, 0, 0, 0, 0, 0, 0, -kLidStep, 0);
            return true;
        case ',':
            applyRigDelta(0, 0, 0, 0, 0, 0, 0, 0, 0, kTiltStep);
            return true;
        case '.':
            applyRigDelta(0, 0, 0, 0, 0, 0, 0, 0, 0, -kTiltStep);
            return true;
        case '0':
            for (uint8_t idx = 0; idx < 4; ++idx) {
                if (g_eye_mask & (1U << idx)) {
                    g_rig.setEye(idx, EyeState{});
                }
            }
            Serial.println(F("[RIG] Reset selected eye(s)"));
            return true;
        case 'b':
            g_rig.triggerBlink();
            return true;
        case 'p':
            printRigSnapshot();
            return false;
        case '?':
            printRigMenu();
            return false;
        default:
            Serial.println(F("[RIG] Unknown key (press '?' for help)"));
            return false;
    }
}

void logGaze(const __FlashStringHelper* label) {
    Serial.print(F("[CMD] Gaze "));
    Serial.print(label);
    Serial.print(F(" ("));
    Serial.print(g_rig.gazeX());
    Serial.print(F(", "));
    Serial.print(g_rig.gazeY());
    Serial.println(F(")"));
}

bool handleKey(char raw_key, uint32_t now_ms) {
    if (raw_key == '\r' || raw_key == '\n') {
        return false;
    }
    char key = static_cast<char>(tolower(static_cast<unsigned char>(raw_key)));

    if (g_rig.isManual()) {
        return handleRigKey(key);
    }

    if (key >= '0' && key <= '4') {
        g_auto_cycle = false;
        g_slide = static_cast<uint8_t>(key - '0');
        g_rig.setMood(EyeMood::Auto);
        g_frame = 0;
        Serial.print(F("[CMD] Hold "));
        logSlide(g_slide);
        return true;
    }

    switch (key) {
        case 'm':
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_eye_mask = 0x0F;
            g_rig.setManualMode(true);
            printRigMenu();
            return true;
        case 'a':
            g_auto_cycle = true;
            g_rig.setMood(EyeMood::Auto);
            g_slide = 0;
            g_frame = 0;
            g_slide_ms = now_ms;
            Serial.println(F("[CMD] 5-Slide Auto Demo"));
            logSlide(g_slide);
            return true;
        case 'e':
            g_rig.setGaze(0, 0);
            holdEyeMood(EyeMood::Auto, F("Auto Choreography"));
            return true;
        case 'n':
            holdEyeMood(EyeMood::Neutral, F("Neutral"));
            return true;
        case 'h':
            holdEyeMood(EyeMood::Happy, F("Happy"));
            return true;
        case 'o':
            holdEyeMood(EyeMood::Surprised, F("Surprised"));
            return true;
        case 'q':
            holdEyeMood(EyeMood::Suspicious, F("Suspicious"));
            return true;
        case 'g':
            holdEyeMood(EyeMood::Angry, F("Angry"));
            return true;
        case 's':
            holdEyeMood(EyeMood::Sad, F("Sad"));
            return true;
        case 'u':
            holdEyeMood(EyeMood::Confused, F("Confused"));
            return true;
        case 'x':
            holdEyeMood(EyeMood::Excited, F("Excited"));
            return true;
        case 'z':
            holdEyeMood(EyeMood::Crazy, F("Crazy"));
            return true;
        case 'f':
            holdEyeMood(EyeMood::Focused, F("Focused"));
            return true;
        case 'y':
            holdEyeMood(EyeMood::Sleepy, F("Sleepy"));
            return true;
        case 'i':
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.nudgeGaze(0, -kGazeStep);
            logGaze(F("Up"));
            return true;
        case 'k':
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.nudgeGaze(0, kGazeStep);
            logGaze(F("Down"));
            return true;
        case 'j':
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.nudgeGaze(-kGazeStep, 0);
            logGaze(F("Left"));
            return true;
        case 'l':
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.nudgeGaze(kGazeStep, 0);
            logGaze(F("Right"));
            return true;
        case 'c':
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.setGaze(0, 0);
            logGaze(F("Center"));
            return true;
        case 'b':
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.triggerBlink();
            Serial.println(F("[CMD] Blink"));
            return true;
        case '?':
            printNormalMenu();
            return false;
        default:
            Serial.print(F("[CMD] Unknown key '"));
            Serial.print(raw_key);
            Serial.println(F("' (press '?' for help)"));
            return false;
    }
}

void handleSerial(uint32_t now_ms) {
    bool dirty = false;
    while (Serial.available() > 0) {
        dirty |= handleKey(static_cast<char>(Serial.read()), now_ms);
    }
    if (dirty) {
        g_frame_ms = now_ms;
        renderSlide(now_ms);
    }
}

bool needsFrameUpdate() {
    if (g_rig.isManual() || g_slide == kEyesSlide) {
        return g_rig.needsUpdate();
    }
    return g_slide != 0;
}

void applyStartupConfig() {
    EyeMood def_mood = static_cast<EyeMood>(OledFaceConfig::kDefaultMoodIdx);
    switch (OledFaceConfig::kStartupMode) {
        case StartupMode::SlideDemo:
            g_auto_cycle = true;
            g_slide = 0;
            g_rig.setMood(EyeMood::Auto);
            printNormalMenu();
            break;
        case StartupMode::HoldMood:
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.setMood(def_mood);
            printNormalMenu();
            break;
        case StartupMode::RigStudio:
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.setMood(def_mood);
            g_rig.setManualMode(true);
            printRigMenu();
            break;
        case StartupMode::EyesAuto:
        default:
            g_auto_cycle = false;
            g_slide = kEyesSlide;
            g_rig.setMood(EyeMood::Auto);
            printNormalMenu();
            break;
    }
}

}  // namespace

void setup() {
    Serial.begin(HardwareCfg::kSerialBaud);
    delay(200);
    Serial.println();
    Serial.println(F("Spider Quadruped — UNO OLED Bring-Up"));

    Wire.begin();
    Wire.setClock(HardwareCfg::kI2cFreq);
#if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(3000, true);
#endif

    g_scan = I2cScanner::scanBus(Wire);
    I2cScanner::printReport(g_scan, Serial);

    uint8_t oled_addr = pickOledAddr(g_scan);
    g_display.setAddress(oled_addr);
    if (!g_display.init()) {
        Serial.print(F("[ERROR] SSD1306 init failed at 0x"));
        Serial.println(oled_addr, HEX);
        Serial.println(F("Check wiring, power, and I2C address (0x3C or 0x3D)."));
        return;
    }

    Serial.print(F("[OK] SSD1306 initialized at 0x"));
    Serial.println(oled_addr, HEX);
    Serial.println(
        OledFaceConfig::kShowPupils
            ? F("[CFG] Style: Rectangular eyes WITH pupils")
            : F("[CFG] Style: Rectangular eyes NO pupils (screen-shift gaze)")
    );
    applyStartupConfig();

    g_slide_ms = millis();
    g_frame_ms = g_slide_ms;
    logSlide(g_slide);
    renderSlide(g_slide_ms);
}

void loop() {
    if (!g_display.isReady()) {
        return;
    }

    uint32_t now_ms = millis();
    handleSerial(now_ms);

    if (!g_rig.isManual() && g_auto_cycle && (now_ms - g_slide_ms >= OledFaceConfig::kSlideMs)) {
        g_slide_ms = now_ms;
        g_slide = (g_slide + 1) % kSlideCount;
        g_frame = 0;
        logSlide(g_slide);
        renderSlide(now_ms);
        g_frame_ms = now_ms;
        return;
    }

    if (needsFrameUpdate() && (now_ms - g_frame_ms >= OledFaceConfig::kFrameMs)) {
        g_frame_ms = now_ms;
        renderSlide(now_ms);
    }
}
