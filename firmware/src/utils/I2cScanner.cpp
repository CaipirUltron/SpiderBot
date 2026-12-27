#include "utils/I2cScanner.hpp"

bool I2cScanResult::contains(uint8_t addr) const {
    for (uint8_t idx = 0; idx < count; ++idx) {
        if (addrs[idx] == addr) {
            return true;
        }
    }
    return false;
}

namespace I2cScanner {

I2cScanResult scanBus(TwoWire& wire) {
    I2cScanResult res;

    // Valid 7-bit I2C addresses span 0x08..0x77 (lower/upper ranges are reserved).
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        wire.beginTransmission(addr);
        uint8_t err = wire.endTransmission();
        if (err == 0 && res.count < I2cScanResult::kMaxDevices) {
            res.addrs[res.count++] = addr;
        }
    }
    return res;
}

void printReport(const I2cScanResult& res, Stream& out) {
    out.println(F("=== I2C Bus Scan ==="));
    if (res.count == 0) {
        out.println(F("No I2C devices found. Check VCC, GND, SDA (A4), SCL (A5)."));
        return;
    }

    out.print(F("Found "));
    out.print(res.count);
    out.println(F(" device(s):"));
    for (uint8_t idx = 0; idx < res.count; ++idx) {
        out.print(F("  - 0x"));
        if (res.addrs[idx] < 0x10) {
            out.print('0');
        }
        out.println(res.addrs[idx], HEX);
    }
}

}  // namespace I2cScanner
