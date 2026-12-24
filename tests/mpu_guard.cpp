// Native test: g++ -std=c++11 -Wall -Wextra -Werror tests/mpu_guard.cpp -o /tmp/mpu-test
#include "../robot_controller/mpu_guard.h"
#include <cassert>
#include <initializer_list>
#include <cstring>

struct FakeWire {
    uint8_t regs[256] = {};
    uint8_t reg = 0, nack = 0, shorten = 0;
    int fail_at = -1;
    void beginTransmission(uint8_t address) { assert(address == 0x68); }
    void write(uint8_t r) { reg = r; }
    int endTransmission(bool stop) { assert(!stop); return reg == nack ? 2 : 0; }
    int requestFrom(uint8_t, uint8_t n) { return n - (reg == shorten); }
    int read() { return reg == fail_at ? -1 : regs[reg++]; }
};

int main() {
    FakeWire w;
    uint8_t data[14];
    auto valid = [&] { return mpu::checked_sample(w, 0x68, data); };
    w.regs[0x1b] = 0x18;
    w.regs[0x1c] = 0x10;
    assert(!valid());  // all zero
    memset(w.regs+0x3b, 0xff, 14);
    assert(!valid());
    w.regs[0x3b+4] = 0x10;
    w.regs[0x3b+5] = 0;
    assert(valid());
    assert(mpu::word_be(data+4) == 4096 && mpu::word_be(data) == -1);
    for (uint8_t reg : {0x3b, 0x1b}) {
        w.nack = reg;
        assert(!valid());
        w.nack = 0;
        w.shorten = reg;
        assert(!valid());
        w.shorten = 0;
        w.fail_at = reg+1;
        assert(!valid());
        w.fail_at = -1;
    }
    w.regs[0x1c] = 0;
    assert(!valid());
    w.regs[0x1c] = 0x10;
    w.regs[0x1b] = 0;
    assert(!valid());
    w.regs[0x1b] = 0x18;
    assert(valid());
}
