#pragma once

// AUTO-GENERATED from config/oled_face.yaml — DO NOT EDIT DIRECTLY.
// Edit config/oled_face.yaml and rebuild to update this header.

#include <stdint.h>

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define OLED_PROGMEM PROGMEM
#else
#define OLED_PROGMEM
#endif

enum class StartupMode : uint8_t {
    EyesAuto = 0,
    SlideDemo = 1,
    HoldMood = 2,
    RigStudio = 3,
};

struct EyeRectCfg {
    int16_t x;
    int16_t y;
    uint8_t w;
    uint8_t h;
    uint8_t r;
    bool is_left;
};

struct MoodPresetCfg {
    uint8_t height_l;
    uint8_t height_r;
    uint8_t pupil_scale_l;
    uint8_t pupil_scale_r;
    uint8_t top_close_l;
    uint8_t top_close_r;
    int8_t top_tilt_l;
    int8_t top_tilt_r;
    uint8_t bot_close_l;
    uint8_t bot_close_r;
    int8_t bot_tilt_l;
    int8_t bot_tilt_r;
    int8_t eye_dy_l;
    int8_t eye_dy_r;
    int8_t gaze_x;
    int8_t gaze_y;
    uint8_t sparkle;
    bool bounce;
    bool orbit;
};

namespace OledFaceConfig {

constexpr StartupMode kStartupMode = static_cast<StartupMode>(0);
constexpr uint8_t kDefaultMoodIdx = 1;
constexpr bool kShowPupils = false;
constexpr uint32_t kSlideMs = 4000UL;
constexpr uint32_t kFrameMs = 40UL;

constexpr int8_t kGazeTravelX = 14;
constexpr int8_t kGazeTravelY = 10;
constexpr int8_t kGazePerspPct = 12;
constexpr int8_t kEaseDivisor = 4;

// Left-to-right: 0 = Outer-L, 1 = Inner-L, 2 = Inner-R, 3 = Outer-R.
const EyeRectCfg kEyeRects[4] OLED_PROGMEM = {
    {24, 28, 15, 20, 4, true},
    {48, 34, 24, 30, 5, true},
    {80, 34, 24, 30, 5, false},
    {104, 28, 15, 20, 4, false},
};

constexpr uint8_t kPresetCount = 11;
const MoodPresetCfg kMoodPresets[kPresetCount] OLED_PROGMEM = {
    {100, 100, 30, 30,   0,   0,    0,    0,   0,   0,    0,    0,    0,    0,    0,    0,   0, false, false},  // neutral
    {108, 108, 38, 38,   0,   0,    0,    0,  22,  22,    0,    0,  -15,  -15,    0,  -15,  30, false, false},  // happy
    {138, 138, 22, 22,   0,   0,    0,    0,   0,   0,    0,    0,  -10,  -10,    0,    0,  30, false, false},  // surprised
    { 46,  46, 24, 24,   0,   0,   18,    5,   0,   0,    0,    0,   10,   10,   55,    0,   0, false, false},  // suspicious
    { 95,  95, 25, 25,  20,  20,   90,   90,   0,   0,    0,    0,    0,    0,    0,    0,   0, false, false},  // angry
    { 90,  90, 30, 30,  18,  18,  -85,  -85,   0,   0,    0,    0,   25,   25,    0,   30,  30, false, false},  // sad
    { 62, 122, 22, 38,   0,   0,    0,    0,   0,   0,    0,    0,   20,  -20,   25,  -10,   0, false, false},  // confused
    {118, 118, 40, 40,   0,   0,    0,    0,   0,   0,    0,    0,    0,    0,    0,    0, 100, true, false},  // excited
    { 68, 124, 16, 44,   0,   0,    0,    0,   0,   0,    0,    0,    0,    0,    0,    0,   0, false, true},  // crazy
    { 60,  60, 28, 28,   0,   0,    0,    0,   0,   0,    0,    0,   10,   10,    0,   15,   0, false, false},  // focused
    { 30,  30, 26, 26,   0,   0,  -20,  -20,   0,   0,    0,    0,   35,   35,    0,   25,   0, false, false}  // sleepy
};

inline EyeRectCfg loadEyeRect(uint8_t idx) {
    EyeRectCfg out;
#if defined(__AVR__)
    memcpy_P(&out, &kEyeRects[idx], sizeof(EyeRectCfg));
#else
    out = kEyeRects[idx];
#endif
    return out;
}

inline MoodPresetCfg loadMoodPreset(uint8_t idx) {
    MoodPresetCfg out;
#if defined(__AVR__)
    memcpy_P(&out, &kMoodPresets[idx], sizeof(MoodPresetCfg));
#else
    out = kMoodPresets[idx];
#endif
    return out;
}

}  // namespace OledFaceConfig
