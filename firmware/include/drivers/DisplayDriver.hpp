#pragma once

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>

#include "config/HardwareCfg.hpp"
#include "core/FaceRig.hpp"
#include "utils/I2cScanner.hpp"

struct DisplayCfg {
    uint8_t width = HardwareCfg::kOledWidth;
    uint8_t height = HardwareCfg::kOledHeight;
    uint8_t addr = HardwareCfg::kOledAddr;
    int8_t reset_pin = HardwareCfg::kOledReset;
};

class DisplayDriver {
public:
    DisplayDriver(const DisplayCfg& cfg, TwoWire& wire);

    bool init();
    bool isReady() const { return m_ready; }
    void setAddress(uint8_t addr) { m_addr = addr; }

    void clear();
    void show();

    void drawHeader(const __FlashStringHelper* title);
    void drawScanSummary(const I2cScanResult& res);
    void drawShapesDemo(uint8_t frame_idx);
    void drawTextDemo(uint32_t uptime_s);
    void drawBouncingBox(int16_t box_x, int16_t box_y, uint8_t box_size);
    void drawFace(const FaceState& face, uint8_t blink_lvl = 0);

private:
    Adafruit_SSD1306 m_oled;
    uint8_t m_addr;
    bool m_ready = false;
};
