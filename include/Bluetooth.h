#pragma once

#include <Arduino.h>

// D0 is the hardware RX; D8 is an alternate RX that avoids the USB serial input.
namespace Bluetooth {
namespace Detail {
constexpr byte RX_BIT = _BV(PB0);
constexpr byte BIT_TICKS = (F_CPU + 64UL * 9600 / 2) / (64UL * 9600);

inline volatile byte &pending() {
    static volatile byte command = 0;
    return command;
}

inline bool sampleAt(byte tick) {
    while (static_cast<int8_t>(TCNT0 - tick) < 0) {
    }
    return PINB & RX_BIT;
}
}

inline void begin() {
    Serial.begin(9600);
    pinMode(8, INPUT_PULLUP);
    const byte status = SREG;
    noInterrupts();
    PCMSK0 |= _BV(PCINT0);
    PCICR |= _BV(PCIE0);
    SREG = status;
}

// Returns the next byte, or -1 if none is waiting.
inline int read() {
    const byte status = SREG;
    noInterrupts();
    const byte command = Detail::pending();
    Detail::pending() = 0;
    SREG = status;
    return command ? command : Serial.read();
}

// D8 shares the Port B interrupt with the wheel encoders.
inline void onPortChange(byte edgeTick, byte previousPins, volatile byte &currentPins) {
    using namespace Detail;
    if (!(previousPins & RX_BIT) || (currentPins & RX_BIT) || !(PCMSK0 & _BV(PCINT0))) {
        return;
    }

    PCMSK0 &= ~_BV(PCINT0);
    interrupts();
    byte tick = edgeTick + BIT_TICKS / 2;
    if (!sampleAt(tick)) {
        byte value = 0;
        for (byte bit = 0; bit < 8; ++bit) {
            tick += BIT_TICKS;
            if (sampleAt(tick)) {
                value |= 1U << bit;
            }
        }
        if (sampleAt(tick + BIT_TICKS) &&
            (value == 'P' || value == 'G' || value == 'L' || value == 'R' ||
             value == 'E' || value == 'N' || value == 'U' || value == 'X')) {
            pending() = value;
        }
    }
    noInterrupts();
    currentPins = (currentPins & ~RX_BIT) | (PINB & RX_BIT);
    PCMSK0 |= _BV(PCINT0);
}
}
