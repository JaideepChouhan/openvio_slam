#pragma once
struct Storage {
    template<class T> void put(int, T) {}
    template<class T> void get(int, T& value) { value = 0; }
} EEPROM;
