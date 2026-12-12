// Minimal stand-in for the Arduino API, so src/main.cpp can run on a computer in
// test/host/test_ordres.cpp and test/host/simulateur_esp32.cpp. Time is simulated; pin writes are recorded.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <functional>
#include <string>

using std::max;
using std::min;

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define SERIAL_8N1 0
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

namespace fake {
inline uint64_t nowUs = 0;
inline uint8_t pins[64] = {};
// Called on every digitalWrite, with the pin, its new level and the time.
inline std::function<void(uint8_t, uint8_t, uint64_t)> onWrite;
} // namespace fake

inline unsigned long micros() { return static_cast<uint32_t>(fake::nowUs); }
inline unsigned long millis() { return static_cast<uint32_t>(fake::nowUs / 1000); }
inline uint32_t esp_random()
{
    static uint32_t boot = 0;
    return ++boot; // identifiants déterministes pour les tests de redémarrage
}
inline void delay(unsigned long ms) { fake::nowUs += ms * 1000ULL; }
inline void delayMicroseconds(unsigned int us) { fake::nowUs += us; }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t level)
{
    fake::pins[pin] = level;
    if (fake::onWrite) {
        fake::onWrite(pin, level, fake::nowUs);
    }
}

class FakeSerial {
public:
    void begin(unsigned long) {}
    void begin(unsigned long, int, int, int) {}
    int read()
    {
        if (input.empty()) {
            return -1;
        }
        const int value = input.front();
        input.pop_front();
        return value;
    }
    int availableForWrite() { return 256; }
    size_t write(const uint8_t* data, size_t length)
    {
        output.append(reinterpret_cast<const char*>(data), length);
        return length;
    }
    std::deque<uint8_t> input;
    std::string output;
};

inline FakeSerial Serial;
inline FakeSerial Serial2;

void setup();
void loop();
