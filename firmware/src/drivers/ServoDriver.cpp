#include "drivers/ServoDriver.hpp"

#include <Arduino.h>

ServoDriver::ServoDriver(const ServoCfg& cfg, TwoWire& wire)
    : m_pwm(cfg.addr, wire),
      m_cfg(cfg) {
    for (uint8_t ch = 0; ch < HardwareCfg::kPcaChannels; ++ch) {
        m_pulse_us[ch] = cfg.mid_us;
        m_active[ch] = false;
    }
}

bool ServoDriver::init() {
    if (!m_pwm.begin()) {
        m_ready = false;
        return false;
    }
    m_pwm.setOscillatorFrequency(m_cfg.osc_hz);
    m_pwm.setPWMFreq(m_cfg.freq_hz);
    delay(10);
    m_ready = true;
    setAllOff();
    return true;
}

bool ServoDriver::setPulseUs(uint8_t ch, uint16_t pulse_us, uint16_t* applied_us, bool clamp) {
    if (!m_ready || ch >= HardwareCfg::kPcaChannels) {
        return false;
    }

    uint16_t safe_us = pulse_us;
    if (clamp) {
        if (safe_us < m_cfg.min_us) {
            safe_us = m_cfg.min_us;
        } else if (safe_us > m_cfg.max_us) {
            safe_us = m_cfg.max_us;
        }
    }

    m_pwm.writeMicroseconds(ch, safe_us);
    m_pulse_us[ch] = safe_us;
    m_active[ch] = true;
    if (applied_us != nullptr) {
        *applied_us = safe_us;
    }
    return true;
}

bool ServoDriver::setChannelOff(uint8_t ch) {
    if (!m_ready || ch >= HardwareCfg::kPcaChannels) {
        return false;
    }
    // Setting off_tick = 4096 sets the PCA9685 FULL_OFF bit (0% output).
    m_pwm.setPWM(ch, 0, 4096);
    m_active[ch] = false;
    return true;
}

void ServoDriver::setAllOff() {
    if (!m_ready) {
        return;
    }
    for (uint8_t ch = 0; ch < HardwareCfg::kPcaChannels; ++ch) {
        m_pwm.setPWM(ch, 0, 4096);
        m_active[ch] = false;
    }
}

uint16_t ServoDriver::pulseUs(uint8_t ch) const {
    if (ch >= HardwareCfg::kPcaChannels) {
        return 0;
    }
    return m_pulse_us[ch];
}

bool ServoDriver::isActive(uint8_t ch) const {
    if (ch >= HardwareCfg::kPcaChannels) {
        return false;
    }
    return m_active[ch];
}
