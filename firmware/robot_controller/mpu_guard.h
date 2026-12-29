#pragma once
#include <stdint.h>

namespace mpu {
constexpr uint8_t gyro_range = 0x18;   // ±2000 deg/s
constexpr uint8_t accel_range = 0x10;  // ±8 g
constexpr float gyro_lsb_per_dps = 16.4f;
constexpr float accel_lsb_per_g = 4096.0f;

// Error codes 1..5 are Wire.endTransmission results. Add 16 for a
// configuration transaction so a missing data burst can be distinguished.
enum : uint8_t { short_read = 6, missing_byte = 7, range_changed = 32,
                 flat_data = 33, settings_changed = 34, identity_changed = 35 };

template<class Bus>
uint8_t transfer(Bus& bus, uint8_t address, uint8_t reg, uint8_t* data, uint8_t n) {
    bus.beginTransmission(address);
    bus.write(reg);
    uint8_t status = bus.endTransmission(false);
    if (status) return status;
    if (bus.requestFrom(address, n) != n) return short_read;
    for (uint8_t i = 0; i < n; ++i) {
        int value = bus.read();
        if (value < 0) return missing_byte;
        data[i] = static_cast<uint8_t>(value);
    }
    return 0;
}

template<class Bus>
bool burst(Bus& bus, uint8_t address, uint8_t reg, uint8_t* data, uint8_t n) {
    return transfer(bus, address, reg, data, n) == 0;
}

inline bool ranges_match(const uint8_t* config) {
    return (config[0] & 0x18) == gyro_range && (config[1] & 0x18) == accel_range;
}

template<class Bus>
uint8_t range_status(Bus& bus, uint8_t address) {
    uint8_t config[2];
    uint8_t status = transfer(bus, address, 0x1B, config, 2);
    if (status) return 16 + status;
    return ranges_match(config) ? 0 : range_changed;
}

template<class Bus>
uint8_t sample_status(Bus& bus, uint8_t address, uint8_t* data) {
    uint8_t status = transfer(bus, address, 0x3B, data, 14);
    if (status) return status;
    status = range_status(bus, address);
    if (status) return status;
    for (uint8_t i = 0; i < 14; ++i)
        if (data[i] != data[0]) return 0;
    return data[0] == 0 || data[0] == 0xff ? flat_data : 0;
}

// Called only during recovery. A sensor reset may leave the bus working
// while changing the measurement units and putting the chip to sleep.
struct Probe {
    uint8_t who = 0xff, power = 0xff;
    uint8_t cfg[5] = {0xff, 0xff, 0xff, 0xff, 0xff};
};

template<class Bus>
uint8_t check_settings(Bus& bus, uint8_t address, uint8_t expected, Probe& p) {
    uint8_t s = transfer(bus, address, 0x75, &p.who, 1);
    if (s) return s;
    if (p.who != expected) return identity_changed;
    s = transfer(bus, address, 0x6B, &p.power, 1);
    if (s) return 16 + s;
    s = transfer(bus, address, 0x19, p.cfg, 5);
    if (s) return 16 + s;
    if (!ranges_match(p.cfg + 2)) return range_changed;
    if (p.power != 1 || p.cfg[0] != 4 || (p.cfg[1] & 7) != 4 ||
        (p.cfg[4] & 0x0f) != 4) return settings_changed;
    return 0;
}

inline int16_t word_be(const uint8_t* bytes) {
    return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
}
}
