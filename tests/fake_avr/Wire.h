// Minimal register bus for the native Uno recovery test only.
#pragma once
#include <stdint.h>
struct Bus {
    uint8_t reg = 0, address = 0, registers[256] = {};
    bool selecting = false;
    int failures = 0;
    uint8_t responding = 0x68, missing_status = 2;
    void begin() {}
    void setClock(long) {}
    void setWireTimeout(int, bool) {}
    void beginTransmission(uint8_t a) { address = a; selecting = true; }
    void write(uint8_t b) {
        if (selecting) reg = b;
        else if (address == 0x68) registers[reg] = b;
        selecting = false;
    }
    int endTransmission(bool = true) {
        if (reg == 0x3b && failures) { --failures; return 2; }
        return address == responding ? 0 : missing_status;
    }
    int requestFrom(uint8_t addr, uint8_t n) { return addr == responding ? n : 0; }
    int available() { return address == responding; }
    int read() { return registers[reg++]; }
} Wire;
