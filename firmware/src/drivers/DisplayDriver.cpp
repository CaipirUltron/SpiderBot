#include "drivers/DisplayDriver.hpp"

#include "config/OledFaceConfig.hpp"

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

void drawStarSparkle(Adafruit_SSD1306& oled, int16_t cx, int16_t cy, uint8_t arm) {
    oled.drawFastHLine(cx - arm, cy, arm * 2 + 1, SSD1306_WHITE);
    oled.drawFastVLine(cx, cy - arm, arm * 2 + 1, SSD1306_WHITE);
    oled.fillCircle(cx, cy, 1, SSD1306_WHITE);
}

void drawTopLid(
    Adafruit_SSD1306& oled,
    const EyeRectCfg& eye,
    int16_t left,
    int16_t top,
    int16_t eff_h,
    uint8_t close_v,
    int8_t tilt_v
) {
    if (close_v == 0 && tilt_v == 0) {
        return;
    }
    int16_t right = left + eye.w;
    int16_t bottom = top + eff_h;
    int16_t base_y = top + (eff_h * close_v) / 200;
    int16_t tilt_px = static_cast<int16_t>((static_cast<int32_t>(eff_h) * 28 * tilt_v) / 10000);

    // Positive tilt slopes inward (\ on left eyes, / on right eyes).
    int16_t y_left = clampInt(eye.is_left ? (base_y - tilt_px) : (base_y + tilt_px), top, bottom);
    int16_t y_right = clampInt(eye.is_left ? (base_y + tilt_px) : (base_y - tilt_px), top, bottom);

    if (y_left <= top && y_right <= top) {
        return;
    }
    oled.fillTriangle(left, top, right, top, right, y_right, SSD1306_BLACK);
    oled.fillTriangle(left, top, right, y_right, left, y_left, SSD1306_BLACK);
}

void drawBotLid(
    Adafruit_SSD1306& oled,
    const EyeRectCfg& eye,
    int16_t left,
    int16_t top,
    int16_t eff_h,
    uint8_t close_v,
    int8_t tilt_v
) {
    if (close_v == 0 && tilt_v == 0) {
        return;
    }
    int16_t right = left + eye.w;
    int16_t bottom = top + eff_h;
    int16_t base_y = bottom - (eff_h * close_v) / 200;
    int16_t tilt_px = static_cast<int16_t>((static_cast<int32_t>(eff_h) * 28 * tilt_v) / 10000);

    int16_t y_left = clampInt(eye.is_left ? (base_y + tilt_px) : (base_y - tilt_px), top, bottom);
    int16_t y_right = clampInt(eye.is_left ? (base_y - tilt_px) : (base_y + tilt_px), top, bottom);

    if (y_left >= bottom && y_right >= bottom) {
        return;
    }
    oled.fillTriangle(left, bottom, right, bottom, right, y_right, SSD1306_BLACK);
    oled.fillTriangle(left, bottom, right, y_right, left, y_left, SSD1306_BLACK);
}

void drawSingleEye(
    Adafruit_SSD1306& oled,
    const EyeRectCfg& eye,
    const EyeState& state,
    uint8_t blink_lvl
) {
    int16_t eff_h = (static_cast<int16_t>(eye.h) * state.height_scale) / 100;

    // Squash blink keeps crisp rounded corners all the way down to a 2 px horizontal bar.
    if (blink_lvl > 0) {
        constexpr uint8_t kBlinkScale[5] = {100, 70, 40, 18, 0};
        uint8_t b_idx = (blink_lvl > 4) ? 4 : blink_lvl;
        eff_h = (eff_h * kBlinkScale[b_idx]) / 100;
    }
    if (eff_h < 2) {
        eff_h = 2;
    }
    if (eff_h > 60) {
        eff_h = 60;
    }

    int16_t eye_x = eye.x + (static_cast<int16_t>(state.eye_dx) * OledFaceConfig::kGazeTravelX) / 100;
    int16_t eye_y = eye.y + (static_cast<int16_t>(state.eye_dy) * OledFaceConfig::kGazeTravelY) / 100;

    int16_t left = clampInt(eye_x - eye.w / 2, 1, oled.width() - eye.w - 1);
    int16_t top = clampInt(eye_y - eff_h / 2, 1, oled.height() - eff_h - 1);
    int16_t cx = left + eye.w / 2;
    int16_t cy = top + eff_h / 2;

    uint8_t eff_r = eye.r;
    if (eff_r > static_cast<uint8_t>(eff_h / 2)) {
        eff_r = static_cast<uint8_t>(eff_h / 2);
    }
    oled.fillRoundRect(left, top, eye.w, eff_h, eff_r, SSD1306_WHITE);

    if (OledFaceConfig::kShowPupils && eff_h >= 12) {
        int16_t pupil_r = (static_cast<int16_t>(eye.w) * state.pupil_scale) / 100;
        if (pupil_r < 2) {
            pupil_r = 2;
        }
        int16_t max_r = (eff_h / 2) - 2;
        if (pupil_r > max_r) {
            pupil_r = max_r;
        }
        int16_t max_dx = (eye.w / 2) - pupil_r - 2;
        int16_t max_dy = (eff_h / 2) - pupil_r - 2;
        if (max_dx < 0) {
            max_dx = 0;
        }
        if (max_dy < 0) {
            max_dy = 0;
        }

        int16_t px = cx + (static_cast<int16_t>(state.pupil_x) * max_dx) / 100;
        int16_t py = cy + (static_cast<int16_t>(state.pupil_y) * max_dy) / 100;
        oled.fillCircle(px, py, pupil_r, SSD1306_BLACK);

        if (state.sparkle >= 40) {
            uint8_t max_arm = (eye.w >= 20) ? 4 : 2;
            uint8_t arm = static_cast<uint8_t>(
                1 + (static_cast<uint16_t>(state.sparkle - 40) * (max_arm - 1)) / 60
            );
            drawStarSparkle(oled, px, py, arm);
        } else if (eye.w >= 20) {
            int16_t hi_off = (pupil_r >= 7) ? 3 : 2;
            oled.fillCircle(px - hi_off, py - hi_off, 2, SSD1306_WHITE);
            if (state.sparkle >= 20) {
                oled.fillRect(px + 2, py + 2, 2, 2, SSD1306_WHITE);
            } else {
                oled.drawPixel(px + hi_off, py + hi_off, SSD1306_WHITE);
            }
        } else {
            oled.fillCircle(px - 1, py - 1, 1, SSD1306_WHITE);
            oled.drawPixel(px + 2, py + 2, SSD1306_WHITE);
        }
    }

    if (eff_h >= 8 && blink_lvl < 3) {
        drawTopLid(oled, eye, left, top, eff_h, state.top_close, state.top_tilt);
        drawBotLid(oled, eye, left, top, eff_h, state.bot_close, state.bot_tilt);
    }
}

}  // namespace

DisplayDriver::DisplayDriver(const DisplayCfg& cfg, TwoWire& wire)
    : m_oled(cfg.width, cfg.height, &wire, cfg.reset_pin),
      m_addr(cfg.addr) {}

bool DisplayDriver::init() {
    // SSD1306_SWITCHCAPVCC enables the internal charge pump from 3.3V/5V VCC.
    m_ready = m_oled.begin(SSD1306_SWITCHCAPVCC, m_addr);
    if (!m_ready) {
        return false;
    }
    m_oled.clearDisplay();
    m_oled.setTextColor(SSD1306_WHITE);
    m_oled.setTextWrap(false);
    m_oled.display();
    return true;
}

void DisplayDriver::clear() {
    if (!m_ready) {
        return;
    }
    m_oled.clearDisplay();
}

void DisplayDriver::show() {
    if (!m_ready) {
        return;
    }
    m_oled.display();
}

void DisplayDriver::drawHeader(const __FlashStringHelper* title) {
    if (!m_ready) {
        return;
    }
    m_oled.fillRect(0, 0, m_oled.width(), 14, SSD1306_WHITE);
    m_oled.setTextSize(1);
    m_oled.setTextColor(SSD1306_BLACK);
    m_oled.setCursor(4, 3);
    m_oled.print(title);
    m_oled.setTextColor(SSD1306_WHITE);
}

void DisplayDriver::drawScanSummary(const I2cScanResult& res) {
    if (!m_ready) {
        return;
    }
    clear();
    drawHeader(F("I2C BUS SCAN"));

    m_oled.setTextSize(1);
    m_oled.setCursor(4, 18);
    m_oled.print(F("Found: "));
    m_oled.print(res.count);
    m_oled.print(F(" dev(s)"));

    if (res.count == 0) {
        m_oled.setCursor(4, 34);
        m_oled.print(F("Check SDA/SCL"));
        show();
        return;
    }

    for (uint8_t idx = 0; idx < res.count && idx < 12; ++idx) {
        uint8_t col = idx % 4;
        uint8_t row = idx / 4;
        m_oled.setCursor(4 + col * 31, 31 + row * 11);
        m_oled.print(F("0x"));
        if (res.addrs[idx] < 0x10) {
            m_oled.print('0');
        }
        m_oled.print(res.addrs[idx], HEX);
    }
    show();
}

void DisplayDriver::drawShapesDemo(uint8_t frame_idx) {
    if (!m_ready) {
        return;
    }
    clear();
    drawHeader(F("ADAFRUIT GFX DEMO"));

    uint8_t pulse_r = 5 + (frame_idx % 12);
    m_oled.drawCircle(24, 40, 18, SSD1306_WHITE);
    m_oled.fillCircle(24, 40, pulse_r, SSD1306_WHITE);

    m_oled.drawRoundRect(50, 22, 28, 36, 5, SSD1306_WHITE);
    m_oled.fillRoundRect(56, 28, 16, 24, 3, SSD1306_WHITE);

    m_oled.drawTriangle(104, 22, 86, 57, 122, 57, SSD1306_WHITE);
    m_oled.drawLine(86, 22, 122, 22, SSD1306_WHITE);

    show();
}

void DisplayDriver::drawTextDemo(uint32_t uptime_s) {
    if (!m_ready) {
        return;
    }
    clear();
    drawHeader(F("SPIDER QUADRUPED"));

    m_oled.setTextSize(2);
    m_oled.setCursor(4, 20);
    m_oled.print(F("OLED OK"));

    m_oled.setTextSize(1);
    m_oled.setCursor(4, 41);
    m_oled.print(F("SSD1306 128x64 I2C"));

    m_oled.setCursor(4, 53);
    m_oled.print(F("Uptime: "));
    m_oled.print(uptime_s);
    m_oled.print(F(" s"));

    show();
}

void DisplayDriver::drawBouncingBox(int16_t box_x, int16_t box_y, uint8_t box_size) {
    if (!m_ready) {
        return;
    }
    clear();
    drawHeader(F("ANIMATION 25 FPS"));
    m_oled.drawRect(0, 16, m_oled.width(), m_oled.height() - 16, SSD1306_WHITE);
    m_oled.fillRoundRect(box_x, box_y, box_size, box_size, 3, SSD1306_WHITE);
    show();
}

void DisplayDriver::drawFace(const FaceState& face, uint8_t blink_lvl) {
    if (!m_ready) {
        return;
    }
    clear();
    for (uint8_t idx = 0; idx < 4; ++idx) {
        EyeRectCfg eye = OledFaceConfig::loadEyeRect(idx);
        drawSingleEye(m_oled, eye, face.eyes[idx], blink_lvl);
    }
    show();
}
