#include "drivers/DisplayDriver.hpp"

namespace {

struct AnimeEye {
    int16_t x;
    int16_t y;
    uint8_t w;
    uint8_t h;
    uint8_t r;
    uint8_t max_dx;
    uint8_t max_dy;
    bool is_left;
};

// Left-to-right: 0 = Outer-L, 1 = Inner-L, 2 = Inner-R, 3 = Outer-R.
// max_dx = 3 leaves >= 2 px gap even if neighboring eyes shift toward each other.
constexpr AnimeEye kAnimeEyes[4] = {
    {15, 24, 18, 24, 8, 3, 10, true},
    {46, 36, 28, 38, 12, 3, 7, true},
    {82, 36, 28, 38, 12, 3, 7, false},
    {113, 24, 18, 24, 8, 3, 10, false},
};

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
    const AnimeEye& eye,
    int16_t left,
    int16_t top,
    uint8_t close_v,
    int8_t tilt_v
) {
    if (close_v == 0 && tilt_v == 0) {
        return;
    }
    int16_t right = left + eye.w;
    int16_t bottom = top + eye.h;
    int16_t base_y = top + (static_cast<int16_t>(eye.h) * close_v) / 200;
    int16_t tilt_px = static_cast<int16_t>((static_cast<int32_t>(eye.h) * 28 * tilt_v) / 10000);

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
    const AnimeEye& eye,
    int16_t left,
    int16_t top,
    uint8_t close_v,
    int8_t tilt_v
) {
    if (close_v == 0 && tilt_v == 0) {
        return;
    }
    int16_t right = left + eye.w;
    int16_t bottom = top + eye.h;
    int16_t base_y = bottom - (static_cast<int16_t>(eye.h) * close_v) / 200;
    int16_t tilt_px = static_cast<int16_t>((static_cast<int32_t>(eye.h) * 28 * tilt_v) / 10000);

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
    const AnimeEye& eye,
    const EyeState& state,
    uint8_t blink_lvl
) {
    int16_t eye_x = eye.x + (static_cast<int16_t>(state.eye_dx) * eye.max_dx) / 100;
    int16_t eye_y = eye.y + (static_cast<int16_t>(state.eye_dy) * eye.max_dy) / 100;
    int16_t left = eye_x - eye.w / 2;
    int16_t top = eye_y - eye.h / 2;
    oled.fillRoundRect(left, top, eye.w, eye.h, eye.r, SSD1306_WHITE);

    int16_t pupil_r = (static_cast<int16_t>(eye.w) * state.pupil_scale) / 100;
    if (pupil_r < 2) {
        pupil_r = 2;
    }
    int16_t max_dx = (eye.w / 2) - pupil_r - 2;
    int16_t max_dy = (eye.h / 2) - pupil_r - 2;
    if (max_dx < 0) {
        max_dx = 0;
    }
    if (max_dy < 0) {
        max_dy = 0;
    }

    int16_t px = eye_x + (static_cast<int16_t>(state.pupil_x) * max_dx) / 100;
    int16_t py = eye_y + (static_cast<int16_t>(state.pupil_y) * max_dy) / 100;
    oled.fillCircle(px, py, pupil_r, SSD1306_BLACK);

    if (state.sparkle >= 40) {
        uint8_t max_arm = (eye.w >= 24) ? 4 : 2;
        uint8_t arm = static_cast<uint8_t>(
            1 + (static_cast<uint16_t>(state.sparkle - 40) * (max_arm - 1)) / 60
        );
        drawStarSparkle(oled, px, py, arm);
    } else if (eye.w >= 24) {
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

    uint8_t blink_pct = static_cast<uint8_t>(blink_lvl * 25);
    uint8_t eff_top = (blink_pct > state.top_close) ? blink_pct : state.top_close;
    uint8_t eff_bot = (blink_pct > state.bot_close) ? blink_pct : state.bot_close;
    int8_t top_tilt = (blink_lvl >= 3) ? 0 : state.top_tilt;
    int8_t bot_tilt = (blink_lvl >= 3) ? 0 : state.bot_tilt;

    drawTopLid(oled, eye, left, top, eff_top, top_tilt);
    drawBotLid(oled, eye, left, top, eff_bot, bot_tilt);

    if (blink_lvl >= 4) {
        oled.drawFastHLine(left + 2, eye_y, eye.w - 4, SSD1306_WHITE);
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
        drawSingleEye(m_oled, kAnimeEyes[idx], face.eyes[idx], blink_lvl);
    }
    show();
}
