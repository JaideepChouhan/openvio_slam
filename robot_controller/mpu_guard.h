#pragma once
#include <stdint.h>

// Keep register selection and conversion factors together. Read back both
// range fields after the data burst so a reset cannot silently change units.
namespace mpu {
constexpr uint8_t gyro_range = 0x18;   // ±2000 deg/s
constexpr uint8_t accel_range = 0x10;  // ±8 g
constexpr float gyro_lsb_per_dps = 16.4f;
constexpr float accel_lsb_per_g = 4096.0f;

template<class Bus>
bool burst(Bus& bus, uint8_t address, uint8_t reg, uint8_t* data, uint8_t n) {
    bus.beginTransmission(address);
    bus.write(reg);
    if (bus.endTransmission(false) != 0 || bus.requestFrom(address, n) != n)
        return false;
    for (uint8_t i = 0; i < n; ++i) {
        int value = bus.read();
        if (value < 0) return false;
        data[i] = static_cast<uint8_t>(value);
    }
    return true;
}

template<class Bus>
bool ranges_ok(Bus& bus, uint8_t address) {
    uint8_t config[2];
    return burst(bus, address, 0x1B, config, 2)
        && (config[0] & 0x18) == gyro_range
        && (config[1] & 0x18) == accel_range;
}

template<class Bus>
bool checked_sample(Bus& bus, uint8_t address, uint8_t* data) {
    if (!burst(bus, address, 0x3B, data, 14) || !ranges_ok(bus, address))
        return false;
    // A floating bus may appear to return a complete all-ones or zero block.
    for (uint8_t i = 0; i < 14; ++i)
        if (data[i] != data[0]) return true;
    return data[0] != 0 && data[0] != 0xff;
}

inline int16_t word_be(const uint8_t* bytes) {
    return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
}
}
