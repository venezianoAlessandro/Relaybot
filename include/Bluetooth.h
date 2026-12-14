#pragma once

#include <Arduino.h>

// D0 is the hardware RX; D8 is an alternate RX that avoids the USB serial input.
// Connect the module's HT output to one of these inputs. Replies and telemetry
// always leave through D1/TX on the hardware UART.
namespace Bluetooth {
struct ReceiveCounts {
    uint16_t d0Bytes;
    uint16_t d8Edges;
    uint16_t d8Frames;
};

namespace Detail {
static volatile ReceiveCounts counts = {};
// Arduino D8 is bit 0 of Port B on the Nano.
constexpr byte RX_BIT = _BV(PB0);
// Arduino's Timer0 advances every 64 CPU cycles. Use it as the D8 UART clock.
// Round the time for one bit to the nearest whole timer tick.
constexpr byte BIT_TICKS = (F_CPU + 64UL * 9600 / 2) / (64UL * 9600);

// D8 holds one pending command. A new valid byte can replace an unread one.
// Zero means the slot is empty.
inline volatile byte &pending() {
    static volatile byte command = 0;
    return command;
}

inline bool sampleAt(byte tick) {
    // Wait until the scheduled sample time. The signed difference handles wrap
    // because each new sample is scheduled less than half a timer cycle away.
    while (static_cast<int8_t>(TCNT0 - tick) < 0) {
    }
    return PINB & RX_BIT;
}
}

inline void begin() {
    Serial.begin(9600);
    // UART is idle high. The pull-up holds D8 high if it is disconnected.
    pinMode(8, INPUT_PULLUP);
    const byte status = SREG;
    noInterrupts();
    // Enable D8 in the shared Port B interrupt mask.
    PCMSK0 |= _BV(PCINT0);
    PCICR |= _BV(PCIE0);
    SREG = status;
}

// Returns the next byte, or -1 if none is waiting.
inline int read() {
    const byte status = SREG;
    noInterrupts();
    // Take and clear the pending byte together so the ISR cannot write between
    // the two operations. Then restore the caller's interrupt state.
    const byte command = Detail::pending();
    Detail::pending() = 0;
    SREG = status;
    // Check D0 only when D8 did not supply a command.
    if (command) {
        return command;
    }
    const int value = Serial.read();
    if (value >= 0) {
        ++Detail::counts.d0Bytes;
    }
    return value;
}

inline ReceiveCounts receiveCounts() {
    const byte status = SREG;
    noInterrupts();
    const ReceiveCounts result = {
        Detail::counts.d0Bytes, Detail::counts.d8Edges, Detail::counts.d8Frames
    };
    SREG = status;
    return result;
}

// main.cpp calls this from the shared Port B interrupt with the timer and pin snapshots.
inline void onPortChange(byte edgeTick, byte previousPins, volatile byte &currentPins) {
    using namespace Detail;
    // UART starts with a high-to-low transition. Ignore other Port B changes.
    if (!(previousPins & RX_BIT) || (currentPins & RX_BIT) || !(PCMSK0 & _BV(PCINT0))) {
        return;
    }

    // Mask only D8 while reading this frame. Other interrupts can still run.
    ++counts.d8Edges;
    PCMSK0 &= ~_BV(PCINT0);
    interrupts();
    byte tick = edgeTick + BIT_TICKS / 2;  // Sample near the middle of the start bit.
    // Verify the start bit, then sample the eight data bits and the stop bit.
    if (!sampleAt(tick)) {
        byte value = 0;
        for (byte bit = 0; bit < 8; ++bit) {
            // UART sends the least significant bit first.
            tick += BIT_TICKS;
            if (sampleAt(tick)) {
                value |= 1U << bit;
            }
        }
        // A valid frame ends high. Keep only the robot's recognized commands.
        if (sampleAt(tick + BIT_TICKS)) {
            ++counts.d8Frames;
            if (value == 'P' || value == 'G' || value == 'L' || value == 'R' ||
                value == 'E' || value == 'N' || value == 'U' || value == 'X') {
                pending() = value;
            }
        }
    }
    noInterrupts();
    // Refresh D8's saved level before re-enabling its edge detector.
    currentPins = (currentPins & ~RX_BIT) | (PINB & RX_BIT);
    PCMSK0 |= _BV(PCINT0);
}
}
