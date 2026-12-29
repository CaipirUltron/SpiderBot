#pragma once

#include <Adafruit_PWMServoDriver.h>
#include <Wire.h>
#include <stdint.h>

#include "config/HardwareCfg.hpp"

struct ServoCfg {
    uint8_t addr = HardwareCfg::kPcaAddr;
    uint8_t freq_hz = HardwareCfg::kServoFreq;
    uint32_t osc_hz = HardwareCfg::kPcaOsc;
    uint16_t min_us = HardwareCfg::kPulseMin;
    uint16_t max_us = HardwareCfg::kPulseMax;
    uint16_t mid_us = HardwareCfg::kPulseMid;
};

class ServoDriver {
public:
    ServoDriver(const ServoCfg& cfg, TwoWire& wire);

    bool init();
    bool isReady() const { return m_ready; }
    uint8_t address() const { return m_cfg.addr; }

    bool setPulseUs(uint8_t ch, uint16_t pulse_us, uint16_t* applied_us = nullptr, bool clamp = true);
    bool setChannelOff(uint8_t ch);
    void setAllOff();

    uint16_t pulseUs(uint8_t ch) const;
    bool isActive(uint8_t ch) const;

private:
    Adafruit_PWMServoDriver m_pwm;
    ServoCfg m_cfg;
    uint16_t m_pulse_us[HardwareCfg::kPcaChannels] = {};
    bool m_active[HardwareCfg::kPcaChannels] = {};
    bool m_ready = false;
};
