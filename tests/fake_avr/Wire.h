// Minimal register bus for the native Uno recovery test only.
#pragma once
#include <stdint.h>
struct Bus {
    uint8_t reg = 0, address = 0, registers[256] = {};
    bool selecting = false;
    int failures = 0;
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
        return address == 0x68 ? 0 : 2;
    }
    int requestFrom(uint8_t addr, uint8_t n) { return addr == 0x68 ? n : 0; }
    int available() { return address == 0x68; }
    int read() { return registers[reg++]; }
} Wire;
