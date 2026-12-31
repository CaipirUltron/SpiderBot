#pragma once

#include <stdint.h>

#include "config/OledFaceConfig.hpp"

// Order of moods >= 1 matches MOOD_KEYS in scripts/gen_oled_config.py.
enum class EyeMood : uint8_t {
    Auto = 0,
    Neutral = 1,
    Happy = 2,
    Surprised = 3,
    Suspicious = 4,
    Angry = 5,
    Sad = 6,
    Confused = 7,
    Excited = 8,
    Crazy = 9,
    Focused = 10,
    Sleepy = 11,
};

// Pure parametric eye rig (11 bytes/eye, fixed-point percentages, hardware-free).
struct EyeState {
    int8_t eye_dx = 0;          // -100..+100 (% of horizontal shift)
    int8_t eye_dy = 0;          // -100..+100 (% of vertical shift)
    uint8_t height_scale = 100; //   15..145  (% of base rectangle height)
    int8_t pupil_x = 0;         // -100..+100 (used when kShowPupils == true)
    int8_t pupil_y = 0;         // -100..+100
    uint8_t pupil_scale = 30;   //   15..65   (% of eye width)
    uint8_t top_close = 0;      //    0..100  (% to midline)
    int8_t top_tilt = 0;        // -100 (outward / \) .. +100 (inward \ /)
    uint8_t bot_close = 0;      //    0..100  (% to midline)
    int8_t bot_tilt = 0;        // -100..+100
    uint8_t sparkle = 0;        //    0..100  (0 normal, 30 bright, 40..100 '+' star)
};

struct FaceState {
    // Left-to-right: 0 = Outer-L, 1 = Inner-L, 2 = Inner-R, 3 = Outer-R
    EyeState eyes[4];
};

// Hardware-independent facial rig controller (usable from IMU, gait, ROS 2, or CLI).
class FaceRig {
public:
    static constexpr uint8_t kBlinkFrames = 7;

    void setMood(EyeMood mood);
    void setGaze(int8_t gaze_x, int8_t gaze_y);
    void nudgeGaze(int8_t dx, int8_t dy);
    void setManualMode(bool enabled);
    void setEye(uint8_t idx, const EyeState& state);
    void triggerBlink();

    // Steps smoothing, active mood animations, and blink by 1 frame. Returns true if still animating.
    bool update();

    const FaceState& current() const { return m_current; }
    FaceState& target() { return m_target; }
    const FaceState& target() const { return m_target; }

    EyeMood mood() const { return m_mood; }
    int8_t gazeX() const { return m_gaze_x; }
    int8_t gazeY() const { return m_gaze_y; }
    uint8_t blinkLevel() const;
    bool isManual() const { return m_manual; }
    bool needsUpdate() const;

    static void clampEyeState(EyeState& state);
    static FaceState buildMoodFace(
        EyeMood mood,
        int8_t gaze_x = 0,
        int8_t gaze_y = 0,
        uint8_t frame_idx = 0
    );

private:
    FaceState m_current;
    FaceState m_target;
    EyeMood m_mood = EyeMood::Auto;
    int8_t m_gaze_x = 0;
    int8_t m_gaze_y = 0;
    uint8_t m_frame = 0;
    uint8_t m_blink_step = kBlinkFrames;
    uint8_t m_auto_blink = kBlinkFrames;
    bool m_manual = false;
    bool m_moving = true;
};
