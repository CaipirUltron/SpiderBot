#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>

struct I2cScanResult {
    static constexpr uint8_t kMaxDevices = 16;

    uint8_t addrs[kMaxDevices] = {};
    uint8_t count = 0;

    bool contains(uint8_t addr) const;
};

namespace I2cScanner {

I2cScanResult scanBus(TwoWire& wire);
void printReport(const I2cScanResult& res, Stream& out);

}  // namespace I2cScanner
