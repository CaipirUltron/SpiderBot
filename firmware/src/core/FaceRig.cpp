#include "core/FaceRig.hpp"

namespace {

int16_t clampInt(int16_t val, int16_t min_v, int16_t max_v) {
    if (val < min_v) {
        return min_v;
    }
    if (val > max_v) {
        return max_v;
    }
    return val;
}

uint16_t intSqrt(uint32_t val) {
    uint32_t root = 0;
    uint32_t bit = 1UL << 14;
    while (bit > val) {
        bit >>= 2;
    }
    while (bit != 0) {
        if (val >= root + bit) {
            val -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    return static_cast<uint16_t>(root);
}

uint8_t evalBlink(uint8_t step) {
    constexpr uint8_t kCurve[7] = {1, 3, 4, 4, 3, 1, 0};
    return step < 7 ? kCurve[step] : 0;
}

bool stepI8(int8_t& cur, int8_t tgt) {
    int16_t diff = static_cast<int16_t>(tgt) - cur;
    if (diff == 0) {
        return false;
    }
    if (diff >= -3 && diff <= 3) {
        cur = tgt;
        return false;
    }
    // 25% exponential ease-out using pure integer math (alpha = 0.25).
    int16_t step = diff / 4;
    if (step == 0) {
        step = (diff > 0) ? 1 : -1;
    }
    cur = static_cast<int8_t>(cur + step);
    return true;
}

bool stepU8(uint8_t& cur, uint8_t tgt) {
    int16_t diff = static_cast<int16_t>(tgt) - cur;
    if (diff == 0) {
        return false;
    }
    if (diff >= -3 && diff <= 3) {
        cur = tgt;
        return false;
    }
    int16_t step = diff / 4;
    if (step == 0) {
        step = (diff > 0) ? 1 : -1;
    }
    cur = static_cast<uint8_t>(cur + step);
    return true;
}

bool stepEye(EyeState& cur, const EyeState& tgt) {
    bool moving = false;
    moving |= stepI8(cur.eye_dx, tgt.eye_dx);
    moving |= stepI8(cur.eye_dy, tgt.eye_dy);
    moving |= stepI8(cur.pupil_x, tgt.pupil_x);
    moving |= stepI8(cur.pupil_y, tgt.pupil_y);
    moving |= stepU8(cur.pupil_scale, tgt.pupil_scale);
    moving |= stepU8(cur.top_close, tgt.top_close);
    moving |= stepI8(cur.top_tilt, tgt.top_tilt);
    moving |= stepU8(cur.bot_close, tgt.bot_close);
    moving |= stepI8(cur.bot_tilt, tgt.bot_tilt);
    moving |= stepU8(cur.sparkle, tgt.sparkle);
    return moving;
}

bool stepFace(FaceState& cur, const FaceState& tgt) {
    bool moving = false;
    for (uint8_t idx = 0; idx < 4; ++idx) {
        moving |= stepEye(cur.eyes[idx], tgt.eyes[idx]);
    }
    return moving;
}

void pickAutoMood(uint8_t frame_idx, EyeMood& mood, int8_t& gx, int8_t& gy, uint8_t& blink_step) {
    // 10 phases mapped cleanly across 0..255 so uint8_t wraps seamlessly.
    blink_step = FaceRig::kBlinkFrames;
    gx = 0;
    gy = 0;
    uint8_t slot = static_cast<uint8_t>((static_cast<uint16_t>(frame_idx) * 10U) / 256U);
    switch (slot) {
        case 0:
            mood = EyeMood::Neutral;
            gx = -85;
            if (frame_idx >= 19) {
                blink_step = frame_idx - 19;
            }
            break;
        case 1:
            mood = EyeMood::Neutral;
            gx = 85;
            gy = -30;
            break;
        case 2:
            mood = EyeMood::Happy;
            break;
        case 3:
            mood = EyeMood::Angry;
            break;
        case 4:
            mood = EyeMood::Confused;
            break;
        case 5:
            mood = EyeMood::Sad;
            break;
        case 6:
            mood = EyeMood::Excited;
            break;
        case 7:
            mood = EyeMood::Crazy;
            break;
        case 8:
            mood = EyeMood::Sleepy;
            break;
        default:
            mood = EyeMood::Suspicious;
            break;
    }
}

bool isDynamicMood(EyeMood mood) {
    return mood == EyeMood::Auto || mood == EyeMood::Excited || mood == EyeMood::Crazy;
}

}  // namespace

void FaceRig::setMood(EyeMood mood) {
    m_manual = false;
    m_mood = mood;
    m_frame = 0;
    m_blink_step = kBlinkFrames;
    m_auto_blink = kBlinkFrames;
    if (mood != EyeMood::Auto) {
        m_target = buildMoodFace(mood, m_gaze_x, m_gaze_y, 0);
    }
    m_moving = true;
}

void FaceRig::setGaze(int8_t gaze_x, int8_t gaze_y) {
    m_manual = false;
    if (m_mood == EyeMood::Auto) {
        m_mood = EyeMood::Neutral;
    }
    m_gaze_x = static_cast<int8_t>(clampInt(gaze_x, -100, 100));
    m_gaze_y = static_cast<int8_t>(clampInt(gaze_y, -100, 100));
    m_target = buildMoodFace(m_mood, m_gaze_x, m_gaze_y, m_frame);
    m_moving = true;
}

void FaceRig::nudgeGaze(int8_t dx, int8_t dy) {
    setGaze(
        static_cast<int8_t>(clampInt(static_cast<int16_t>(m_gaze_x) + dx, -100, 100)),
        static_cast<int8_t>(clampInt(static_cast<int16_t>(m_gaze_y) + dy, -100, 100))
    );
}

void FaceRig::setManualMode(bool enabled) {
    m_manual = enabled;
    m_blink_step = kBlinkFrames;
    m_auto_blink = kBlinkFrames;
    if (enabled) {
        EyeMood base = (m_mood == EyeMood::Auto) ? EyeMood::Neutral : m_mood;
        m_target = buildMoodFace(base, m_gaze_x, m_gaze_y, m_frame);
    } else if (m_mood != EyeMood::Auto) {
        m_target = buildMoodFace(m_mood, m_gaze_x, m_gaze_y, m_frame);
    }
    m_moving = true;
}

void FaceRig::setEye(uint8_t idx, const EyeState& state) {
    if (idx >= 4) {
        return;
    }
    m_manual = true;
    m_target.eyes[idx] = state;
    clampEyeState(m_target.eyes[idx]);
    m_moving = true;
}

void FaceRig::triggerBlink() {
    if (!m_manual && m_mood == EyeMood::Auto) {
        m_mood = EyeMood::Neutral;
        m_target = buildMoodFace(m_mood, m_gaze_x, m_gaze_y, m_frame);
    }
    m_blink_step = 0;
    m_moving = true;
}

bool FaceRig::update() {
    m_auto_blink = kBlinkFrames;
    if (!m_manual) {
        if (m_mood == EyeMood::Auto) {
            EyeMood auto_mood = EyeMood::Neutral;
            int8_t gx = 0;
            int8_t gy = 0;
            pickAutoMood(m_frame, auto_mood, gx, gy, m_auto_blink);
            m_target = buildMoodFace(auto_mood, gx, gy, m_frame);
        } else if (m_mood == EyeMood::Excited || m_mood == EyeMood::Crazy) {
            m_target = buildMoodFace(m_mood, m_gaze_x, m_gaze_y, m_frame);
        }
    }

    m_moving = stepFace(m_current, m_target);
    ++m_frame;

    if (m_blink_step < kBlinkFrames) {
        ++m_blink_step;
    }
    return needsUpdate();
}

uint8_t FaceRig::blinkLevel() const {
    uint8_t manual_lvl = (m_blink_step > 0 && m_blink_step <= kBlinkFrames)
        ? evalBlink(m_blink_step - 1)
        : 0;
    uint8_t auto_lvl = evalBlink(m_auto_blink);
    return (manual_lvl > auto_lvl) ? manual_lvl : auto_lvl;
}

bool FaceRig::needsUpdate() const {
    if (m_blink_step < kBlinkFrames || m_moving) {
        return true;
    }
    return !m_manual && isDynamicMood(m_mood);
}

void FaceRig::clampEyeState(EyeState& state) {
    state.eye_dx = static_cast<int8_t>(clampInt(state.eye_dx, -100, 100));
    state.eye_dy = static_cast<int8_t>(clampInt(state.eye_dy, -100, 100));
    state.pupil_scale = static_cast<uint8_t>(clampInt(state.pupil_scale, 15, 65));
    state.top_close = static_cast<uint8_t>(clampInt(state.top_close, 0, 100));
    state.top_tilt = static_cast<int8_t>(clampInt(state.top_tilt, -100, 100));
    state.bot_close = static_cast<uint8_t>(clampInt(state.bot_close, 0, 100));
    state.bot_tilt = static_cast<int8_t>(clampInt(state.bot_tilt, -100, 100));
    state.sparkle = static_cast<uint8_t>(clampInt(state.sparkle, 0, 100));

    int32_t px = state.pupil_x;
    int32_t py = state.pupil_y;
    uint32_t mag_sq = static_cast<uint32_t>(px * px + py * py);
    if (mag_sq > 10000UL) {
        uint16_t mag = intSqrt(mag_sq);
        if (mag > 0) {
            state.pupil_x = static_cast<int8_t>((px * 100L) / mag);
            state.pupil_y = static_cast<int8_t>((py * 100L) / mag);
        }
    }
}

FaceState FaceRig::buildMoodFace(
    EyeMood mood,
    int8_t gaze_x,
    int8_t gaze_y,
    uint8_t frame_idx
) {
    FaceState face;

    for (uint8_t idx = 0; idx < 4; ++idx) {
        EyeState& eye = face.eyes[idx];
        bool is_left = (idx < 2);
        int16_t px = gaze_x;
        int16_t py = gaze_y;

        switch (mood) {
            case EyeMood::Happy:
                eye.pupil_scale = 37;
                py -= 15;
                eye.bot_close = 25;
                eye.sparkle = 30;
                break;
            case EyeMood::Angry:
                eye.pupil_scale = 25;
                eye.top_close = 28;
                eye.top_tilt = 90;
                break;
            case EyeMood::Sad:
                eye.eye_dy = 25;
                py += 35;
                eye.top_close = 22;
                eye.top_tilt = -85;
                eye.sparkle = 30;
                break;
            case EyeMood::Confused:
                px += 25;
                py -= 10;
                if (is_left) {
                    eye.eye_dy = 20;
                    eye.top_close = 60;
                    eye.pupil_scale = 22;
                } else {
                    eye.eye_dy = -20;
                    eye.pupil_scale = 38;
                }
                break;
            case EyeMood::Excited: {
                constexpr int8_t kBounce[4] = {0, -45, -75, -25};
                eye.eye_dy = kBounce[(frame_idx / 2) % 4];
                eye.pupil_scale = 40;
                eye.sparkle = 100;
                break;
            }
            case EyeMood::Crazy: {
                constexpr int8_t kOrbitX[8] = {-75, -35, 35, 75, 55, 0, -55, -20};
                constexpr int8_t kOrbitY[8] = {-55, 55, -35, 35, 70, -70, 20, -35};
                uint8_t step = (frame_idx / 2) % 8;
                int8_t dir = is_left ? 1 : -1;
                eye.eye_dy = (step & 1) ? (20 * dir) : (-20 * dir);
                eye.pupil_scale = is_left ? 16 : 44;
                px += kOrbitX[step] * dir;
                py += kOrbitY[step] * -dir;
                break;
            }
            case EyeMood::Focused:
                py += 15;
                eye.top_close = 62;
                eye.bot_close = 18;
                break;
            case EyeMood::Sleepy:
                eye.eye_dy = 35;
                py += 25;
                eye.pupil_scale = 26;
                eye.top_close = 78;
                eye.top_tilt = -25;
                eye.bot_close = 15;
                break;
            case EyeMood::Suspicious:
                px += 55;
                eye.pupil_scale = 24;
                eye.top_close = 52;
                eye.top_tilt = is_left ? 35 : 10;
                eye.bot_close = 45;
                break;
            case EyeMood::Neutral:
            case EyeMood::Auto:
            default:
                break;
        }
        eye.pupil_x = static_cast<int8_t>(clampInt(px, -100, 100));
        eye.pupil_y = static_cast<int8_t>(clampInt(py, -100, 100));
        clampEyeState(eye);
    }
    return face;
}
