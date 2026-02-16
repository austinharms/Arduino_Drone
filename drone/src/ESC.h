#ifndef DRONE_ESC_H_
#define DRONE_ESC_H_
#include <Arduino.h>
#include "Defines.h"

#ifndef ESC_PORT
#define ESC_PORT PORTD
#define ESC_DIR_PORT DDRD
#endif

#ifndef LIMIT_50HZ_ESC_UPDATE_RATE
#define LIMIT_50HZ_ESC_UPDATE_RATE 0
#endif

// Very simple PWM controller for controlling the 4 ESCs
// Requires all motors be on the same processor port 
class ESCClass
{
public:
    static constexpr uint8_t ESC0_PORT_BIT = 0b10000000;
    static constexpr uint8_t ESC1_PORT_BIT = 0b01000000;
    static constexpr uint8_t ESC2_PORT_BIT = 0b00100000;
    static constexpr uint8_t ESC3_PORT_BIT = 0b00001000;
    static constexpr uint8_t ALL_ESC_PORT_BITS = ESC0_PORT_BIT | ESC1_PORT_BIT | ESC2_PORT_BIT | ESC3_PORT_BIT;

    inline ESCClass() {
        ESC_DIR_PORT |= ALL_ESC_PORT_BITS;
    }

    inline void resetSpeeds() { 
        speeds[0] = 1000;
        speeds[1] = 1000;
        speeds[2] = 1000;
        speeds[3] = 1000;
    }

    inline void setESCSpeed(uint8_t index, int16_t speed) {
        speeds[index] = speed;
    }

    inline int16_t getESCSpeed(uint8_t index) {
        return speeds[index];
    }

    // Split writing into 2 methods to allow using the minimum 1ms of "dead time" to do other things
    // endWrite must be called within 1 ms of calling this function
    inline void beginWrite() {
#if LIMIT_50HZ_ESC_UPDATE_RATE
    if (++cycle >= ESC_UPDATE_CYCLE_COUNT) {
#endif
            writeStart = micros();
            ESC_PORT |= ALL_ESC_PORT_BITS;
#if LIMIT_50HZ_ESC_UPDATE_RATE
        }
#endif
    }

    inline void endWrite() {
#if LIMIT_50HZ_ESC_UPDATE_RATE
        if (cycle >= ESC_UPDATE_CYCLE_COUNT) {
#endif
            uint32_t diff;
            while ((diff = micros() - writeStart) < 2000) {
                if (diff >= speeds[2]) ESC_PORT &= ~ESC2_PORT_BIT;
                if (diff >= speeds[3]) ESC_PORT &= ~ESC3_PORT_BIT;
                if (diff >= speeds[0]) ESC_PORT &= ~ESC0_PORT_BIT;
                if (diff >= speeds[1]) ESC_PORT &= ~ESC1_PORT_BIT;
            }

            ESC_PORT &= ~ALL_ESC_PORT_BITS;
#if LIMIT_50HZ_ESC_UPDATE_RATE
            cycle = 0;
        }
#endif
    }

private:
    int16_t speeds[4] = { 1000, 1000, 1000, 1000 };
    uint32_t writeStart = 0;
#if LIMIT_50HZ_ESC_UPDATE_RATE
    static constexpr uint8_t ESC_UPDATE_CYCLE_COUNT = DRONE_UPDATE_FREQUENCY / 50;
    uint8_t cycle = 0;
#endif
};

extern ESCClass ESC;
#endif