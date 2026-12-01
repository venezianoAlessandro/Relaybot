#include <Arduino.h>
#include "Bluetooth.h"

class InterruptGuard {
public:
    InterruptGuard() : savedStatus(SREG) {
        noInterrupts();
    }

    ~InterruptGuard() {
        asm volatile("" ::: "memory");
        SREG = savedStatus;
    }

private:
    const byte savedStatus;
};

const byte SERVO_PIN = 13;
const byte TRIGGER_PIN = 2;
const byte ECHO_PIN = 12;
const byte LEFT_ENCODER = 10;
const byte RIGHT_ENCODER = 11;
// Sensor D1..D8 connect to Nano A0..A7, left to right.
const byte LINE_PINS[] = {A0, A1, A2, A3, A4, A5, A6, A7};
const bool LINE_BLACK_HIGH = true;
const int LINE_BLACK_HIGH_THRESHOLD = 700;
const int LINE_BLACK_LOW_THRESHOLD = 323;
const byte LINE_CONFIRM_SAMPLES = 3;
const unsigned long LINE_SAMPLE_MS = 15;
const unsigned long LINE_LOSS_MS = 60;
const unsigned long ENCODER_DEBOUNCE_US = 300;
const unsigned long ENCODER_REPORT_INTERVAL_MS = 200;
// Motor driver pins from the original Bluetooth control sketch.
const byte RIGHT_FORWARD = 3;
const byte RIGHT_BACKWARD = 5;
const byte LEFT_FORWARD = 6;
const byte LEFT_BACKWARD = 9;
const unsigned long JOG_MS = 100;
const unsigned long ENTRY_PULSE_MS = 180;
const byte ENTRY_MAX_PULSES = 8;
// Half of a 29.5 cm cell plus a 5 cm starting offset outside the maze.
const float ENTRY_TRAVEL_CM = 19.75f;
const float CELL_TRAVEL_CM = 29.5f;
// 220 ms produced about 45–50 degrees. Tune each side on the floor.
const unsigned long TURN_LEFT_MS = 420;
const unsigned long TURN_RIGHT_MS = 420;
const unsigned long U_TURN_MS = 2 * TURN_RIGHT_MS;
const unsigned long MOTOR_START_BOOST_MS = 50;
// Motor duty cycle, from 0 (off) to 255 (full power).
const byte MOTOR_START_PWM = 255;
const byte RIGHT_CRUISE_PWM = 170;
const byte LEFT_FORWARD_PWM = 225;
const unsigned long SENSOR_SETTLE_MS = 350;
const float MIN_FRONT_CLEARANCE_CM = 20.0f;
const float MIN_TURN_CLEARANCE_CM = 20.0f;
const int FRONT_ANGLE = 90;
const int SCAN_ANGLES[] = {0, FRONT_ANGLE, 180, FRONT_ANGLE};
// Pulse widths for the three physical headings. Tune each side independently.
const int SERVO_0_US = 600;
const int SERVO_CENTER_US = 1500;
const int SERVO_180_US = 2400;
const unsigned long PING_INTERVAL_MS = 80;
const unsigned long LIVE_PING_INTERVAL_MS = 60;
const unsigned long SIDE_READING_MAX_AGE_MS = 2500;
const float SIDE_CORRECTION_CM = 7.0f;
const unsigned long ECHO_TIMEOUT_US = 24000;
const unsigned int TIMER_TICKS_PER_US = F_CPU / 8 / 1000000;

int radarAngle = SCAN_ANGLES[0];
byte scanIndex = 0;
byte sampleCount = 0;
float samples[3];
unsigned long aimedAt = 0;
unsigned long lastPing = 0;
enum class Motion { Idle, Checking, CheckingTurn, Starting, Moving, Turning };
Motion motion = Motion::Idle;
unsigned long motionStarted = 0;
unsigned long turnDuration = 0;
int requestedTurn = 0;
bool turnSideChecked = false;
bool entering = false;
bool entryNeedsLine = false;
byte entryPulses = 0;
float entryStartDistance = 0;
float entryLastDistance = 0;
bool entrySawLine = false;
byte lineMask = 0;
int lineError = 0;
bool lineVisible = false;
byte lineConfirmations = 0;
int previousLineError = 0;
unsigned long lastLineSample = 0;
unsigned long lastSeenLine = 0;
volatile uint32_t leftEncoderTicks = 0;
volatile uint32_t rightEncoderTicks = 0;
unsigned long lastLeftEncoderEdge = 0UL - ENCODER_DEBOUNCE_US;
unsigned long lastRightEncoderEdge = 0UL - ENCODER_DEBOUNCE_US;
volatile byte lastPortBPins = 0;
unsigned long lastEncoderReport = 0;
float leftWallCm = -1;
float rightWallCm = -1;
unsigned long leftWallAt = 0;
unsigned long rightWallAt = 0;

enum class EchoState : byte { Idle, WaitingRise, WaitingFall, Ready };
volatile EchoState liveEcho = EchoState::Idle;
volatile unsigned long echoRise = 0;
volatile unsigned long echoWidth = 0;
unsigned long livePingAt = 0;

// The wheel encoders on D10 and D11 share the Port B pin-change interrupt.
const byte ENCODER_MASK = _BV(PB2) | _BV(PB3);
ISR(PCINT0_vect) {
    const byte edgeTick = TCNT0;
    const byte previousPins = lastPortBPins;
    const byte pins = PINB;
    lastPortBPins = pins;
    if ((pins ^ previousPins) & _BV(PB4)) {
        if (liveEcho == EchoState::WaitingRise && (pins & _BV(PB4))) {
            echoRise = micros();
            liveEcho = EchoState::WaitingFall;
        } else if (liveEcho == EchoState::WaitingFall && !(pins & _BV(PB4))) {
            echoWidth = micros() - echoRise;
            liveEcho = EchoState::Ready;
        }
    }
    const byte rising = (pins & ~previousPins) & ENCODER_MASK;
    if (rising) {
        const unsigned long now = micros();
        if ((rising & _BV(PB2)) && now - lastLeftEncoderEdge >= ENCODER_DEBOUNCE_US) {
            lastLeftEncoderEdge = now;
            ++leftEncoderTicks;
        }
        if ((rising & _BV(PB3)) && now - lastRightEncoderEdge >= ENCODER_DEBOUNCE_US) {
            lastRightEncoderEdge = now;
            ++rightEncoderTicks;
        }
    }
    Bluetooth::onPortChange(edgeTick, previousPins, lastPortBPins);
}

struct EncoderTicks {
    uint32_t left;
    uint32_t right;
};
EncoderTicks moveStartTicks;

EncoderTicks readEncoderTicks() {
    const InterruptGuard guard;
    return {leftEncoderTicks, rightEncoderTicks};
}

void reportEncoderTicks() {
    const EncoderTicks ticks = readEncoderTicks();
    Serial.print(F("ENC,"));
    Serial.print(ticks.left);
    Serial.print(',');
    Serial.println(ticks.right);
}

uint16_t servoPulseTicks(int angle) {
    const int pulseUs = angle <= FRONT_ANGLE ?
        map(angle, 0, FRONT_ANGLE, SERVO_0_US, SERVO_CENTER_US) :
        map(angle, FRONT_ANGLE, 180, SERVO_CENTER_US, SERVO_180_US);
    return pulseUs * TIMER_TICKS_PER_US;
}

volatile uint16_t nextPulseTicks;

// D13 is PB5 on the Nano. Timer1 schedules both pulse edges.
ISR(TIMER1_COMPA_vect) {
    OCR1B = nextPulseTicks;
    PORTB |= _BV(PB5);
}

ISR(TIMER1_COMPB_vect) {
    PORTB &= ~_BV(PB5);
}

void startServoTimer() {
    const InterruptGuard guard;
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = 20000UL * TIMER_TICKS_PER_US - 1;
    nextPulseTicks = servoPulseTicks(radarAngle);
    OCR1B = nextPulseTicks;
    TIFR1 = _BV(OCF1A) | _BV(OCF1B);
    TIMSK1 = _BV(OCIE1A) | _BV(OCIE1B);
    TCCR1B = _BV(WGM12) | _BV(CS11);
}

void aimRadar(int angle) {
    radarAngle = angle;
    const uint16_t pulseTicks = servoPulseTicks(radarAngle);
    const InterruptGuard guard;
    nextPulseTicks = pulseTicks;
}

void startScanAt(int angle) {
    aimRadar(angle);
    aimedAt = millis();
    sampleCount = 0;
}

// Returns the distance in centimeters, or -1 if no echo is received.
float measureDistance() {
    digitalWrite(TRIGGER_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIGGER_PIN, LOW);
    const unsigned long echoUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

    return echoUs == 0 ? -1.0f : echoUs * 0.01715f;
}

void printRadarReading(float distanceCm) {
    Serial.print(F("RADAR,"));
    Serial.print(radarAngle);
    Serial.print(',');
    if (distanceCm < 0) {
        Serial.println(F("NO_ECHO"));
    } else {
        Serial.println(distanceCm, 1);
    }
}

void readLine() {
    byte hits = 0;
    byte candidate = 0;
    byte first = 8;
    byte last = 0;
    int total = 0;
    for (byte i = 0; i < sizeof(LINE_PINS); ++i) {
        const int value = analogRead(LINE_PINS[i]);
        const bool black = LINE_BLACK_HIGH ? value >= LINE_BLACK_HIGH_THRESHOLD :
                                             value <= LINE_BLACK_LOW_THRESHOLD;
        if (black) {
            candidate |= 1U << i;
            first = min(first, i);
            last = i;
            total += 2 * static_cast<int>(i) - 7;
            ++hits;
        }
    }
    // Accept a narrow, contiguous strip only after consistent consecutive samples.
    lineVisible = false;
    lineError = 0;
    lineMask = 0;
    if (hits == 0 || hits > 4 || last - first + 1 != hits) {
        lineConfirmations = 0;
        return;
    }
    const int error = total * 10 / hits;
    lineConfirmations = abs(error - previousLineError) <= 20 ?
        min(LINE_CONFIRM_SAMPLES, static_cast<byte>(lineConfirmations + 1)) : 1;
    previousLineError = error;
    if (lineConfirmations >= LINE_CONFIRM_SAMPLES) {
        lineVisible = true;
        lineError = error;
        lineMask = candidate;
    }
}

void driveForwardOnLine() {
    const bool starting = motion == Motion::Starting;
    const int left = starting ? MOTOR_START_PWM : LEFT_FORWARD_PWM;
    const int right = starting ? MOTOR_START_PWM : RIGHT_CRUISE_PWM;
    const unsigned long now = millis();
    int wallCorrection = 0;
    if (leftWallCm > 0 && now - leftWallAt <= SIDE_READING_MAX_AGE_MS) {
        wallCorrection += max(0.0f, SIDE_CORRECTION_CM - leftWallCm) * 4;
    }
    if (rightWallCm > 0 && now - rightWallAt <= SIDE_READING_MAX_AGE_MS) {
        wallCorrection -= max(0.0f, SIDE_CORRECTION_CM - rightWallCm) * 4;
    }
    const int correction = lineVisible ? lineError : constrain(wallCorrection, -24, 24);
    analogWrite(LEFT_FORWARD, constrain(left + correction, 0, 255));
    analogWrite(RIGHT_FORWARD, constrain(right - correction, 0, 255));
}

void clearLiveEcho() {
    const InterruptGuard guard;
    PCMSK0 &= ~_BV(PCINT4);
    liveEcho = EchoState::Idle;
}

void stopMotorOutputs() {
    analogWrite(RIGHT_FORWARD, 0);
    analogWrite(LEFT_FORWARD, 0);
    digitalWrite(RIGHT_BACKWARD, LOW);
    digitalWrite(LEFT_BACKWARD, LOW);
    clearLiveEcho();
}

void checkMovingClearance() {
    if (motion != Motion::Starting && motion != Motion::Moving && motion != Motion::Turning) {
        return;
    }
    const EchoState state = liveEcho;
    if (state == EchoState::Idle) {
        const unsigned long now = millis();
        if (now - lastPing < LIVE_PING_INTERVAL_MS) {
            return;
        }
        {
            const InterruptGuard guard;
            lastPortBPins = (lastPortBPins & ~_BV(PB4)) | (PINB & _BV(PB4));
            liveEcho = EchoState::WaitingRise;
            PCMSK0 |= _BV(PCINT4);
        }
        lastPing = now;
        livePingAt = micros();
        digitalWrite(TRIGGER_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(TRIGGER_PIN, LOW);
        return;
    }
    if (state != EchoState::Ready && micros() - livePingAt < ECHO_TIMEOUT_US) {
        return;
    }

    // The ISR stops writing echoWidth once it marks the sample ready.
    const unsigned long width = state == EchoState::Ready ? echoWidth : 0;
    clearLiveEcho();
    const float clearance = motion == Motion::Turning ? MIN_TURN_CLEARANCE_CM :
                                                       MIN_FRONT_CLEARANCE_CM;
    const float distance = width * 0.01715f;
    if (width > 0 && width <= ECHO_TIMEOUT_US && distance >= clearance) {
        return;
    }

    stopMotorOutputs();
    entering = false;
    motion = Motion::Idle;
    startScanAt(SCAN_ANGLES[scanIndex]);
    if (width == 0 || width > ECHO_TIMEOUT_US) {
        Serial.println(F("MOVE,LIVE_NO_ECHO"));
    } else {
        Serial.print(F("MOVE,OBSTACLE,"));
        Serial.println(distance, 1);
    }
}
void setup() {
    pinMode(LEFT_ENCODER, INPUT_PULLUP);
    pinMode(RIGHT_ENCODER, INPUT_PULLUP);
    Bluetooth::begin();
    {
        const InterruptGuard guard;
        lastPortBPins = PINB;
        PCMSK0 |= _BV(PCINT2) | _BV(PCINT3);
        PCIFR = _BV(PCIF0);
        PCICR |= _BV(PCIE0);
    }
    pinMode(RIGHT_FORWARD, OUTPUT);
    pinMode(RIGHT_BACKWARD, OUTPUT);
    pinMode(LEFT_FORWARD, OUTPUT);
    pinMode(LEFT_BACKWARD, OUTPUT);
    digitalWrite(RIGHT_FORWARD, LOW);
    digitalWrite(RIGHT_BACKWARD, LOW);
    digitalWrite(LEFT_FORWARD, LOW);
    // Timer1 runs the servo, so D9 is only used as a digital LOW.
    digitalWrite(LEFT_BACKWARD, LOW);
    pinMode(TRIGGER_PIN, OUTPUT);
    digitalWrite(TRIGGER_PIN, LOW);
    pinMode(ECHO_PIN, INPUT);
    pinMode(SERVO_PIN, OUTPUT);
    digitalWrite(SERVO_PIN, LOW);

    startServoTimer();
    startScanAt(SCAN_ANGLES[scanIndex]);
}

void checkFrontAndMove(float distanceCm) {
    motion = Motion::Idle;
    if (entering && distanceCm >= 0) {
        if (entryPulses == 0) {
            entryStartDistance = entryLastDistance = distanceCm;
        } else {
            const float step = entryLastDistance - distanceCm;
            if (step < -2.0f || step > 12.0f) {
                entering = false;
                Serial.println(F("ENTRY,UNSTABLE"));
                return;
            }
            entryLastDistance = distanceCm;
        }
        const float traveled = entryStartDistance - distanceCm;
        Serial.print(F("ENTRY,PROGRESS,"));
        Serial.println(traveled, 1);
        const float target = entryNeedsLine ? ENTRY_TRAVEL_CM : CELL_TRAVEL_CM;
        if (traveled >= target - 1.0f) {
            entering = false;
            Serial.println(!entryNeedsLine || entrySawLine ? F("ENTRY,DONE") : F("ENTRY,NO_LINE"));
            return;
        }
        if (entryPulses >= ENTRY_MAX_PULSES) {
            entering = false;
            Serial.println(F("ENTRY,LIMIT"));
            return;
        }
    }

    if (distanceCm < 0) {
        entering = false;
        Serial.println(F("MOVE,NO_ECHO"));
    } else if (distanceCm < MIN_FRONT_CLEARANCE_CM) {
        entering = false;
        Serial.println(F("MOVE,BLOCKED"));
    } else {
        if (entering) {
            ++entryPulses;
        }
        Serial.println(F("MOVE,START"));
        moveStartTicks = readEncoderTicks();
        motionStarted = millis();
        motion = Motion::Starting;
        driveForwardOnLine();
    }
}

void updateMotors(unsigned long now) {
    if (motion != Motion::Starting && motion != Motion::Moving && motion != Motion::Turning) {
        return;
    }
    const unsigned long elapsed = now - motionStarted;
    const unsigned long duration = motion == Motion::Turning ? turnDuration :
                                   (entering ? ENTRY_PULSE_MS : JOG_MS);
    if (elapsed >= duration) {
        stopMotorOutputs();
        if (entering) {
            motion = Motion::Checking;
            startScanAt(FRONT_ANGLE);
            return;
        }
        const EncoderTicks endTicks = readEncoderTicks();
        motion = Motion::Idle;
        startScanAt(SCAN_ANGLES[scanIndex]);
        Serial.print(F("JOG,"));
        Serial.print(endTicks.left - moveStartTicks.left);
        Serial.print(',');
        Serial.println(endTicks.right - moveStartTicks.right);
        Serial.println(F("MOVE,DONE"));
    } else if (motion == Motion::Starting && elapsed >= MOTOR_START_BOOST_MS) {
        motion = Motion::Moving;
        driveForwardOnLine();
    }
}

void startTurn(int command) {
    const bool left = command == 'L';
    Serial.println(F("MOVE,START"));
    moveStartTicks = readEncoderTicks();
    turnDuration = command == 'U' ? U_TURN_MS : (left ? TURN_LEFT_MS : TURN_RIGHT_MS);
    motionStarted = millis();
    motion = Motion::Turning;
    leftWallCm = rightWallCm = -1;
    // D9 shares Timer1 with the servo, so drive it as an on/off output.
    digitalWrite(left ? LEFT_BACKWARD : RIGHT_BACKWARD, HIGH);
    digitalWrite(left ? RIGHT_FORWARD : LEFT_FORWARD, HIGH);
}

void handleCommand() {
    const int command = Bluetooth::read();
    if (command == 'P') {
        Serial.println(F("LINK,RELAYBOT,2"));
    } else if (command == 'X') {
        stopMotorOutputs();
        entering = false;
        motion = Motion::Idle;
        startScanAt(SCAN_ANGLES[scanIndex]);
        Serial.println(F("MOVE,STOPPED"));
    } else if ((command == 'G' || command == 'E' || command == 'N') && motion == Motion::Idle) {
        entering = command != 'G';
        entryNeedsLine = command == 'E';
        entryPulses = 0;
        entrySawLine = false;
        startScanAt(FRONT_ANGLE);
        motion = Motion::Checking;
        Serial.println(F("MOVE,CHECKING"));
    } else if ((command == 'L' || command == 'R' || command == 'U') && motion == Motion::Idle) {
        requestedTurn = command;
        turnSideChecked = false;
        startScanAt(command == 'L' ? 135 : 45);
        motion = Motion::CheckingTurn;
        Serial.println(F("TURN,CHECKING"));
    }
}

void updateLine(unsigned long now) {
    if (now - lastLineSample < LINE_SAMPLE_MS) {
        return;
    }
    lastLineSample = now;
    readLine();
    if (lineVisible) {
        lastSeenLine = now;
        if (entering) {
            entrySawLine = true;
        }
    }

    if (motion != Motion::Starting && motion != Motion::Moving) {
        return;
    }
    if (entering && entryNeedsLine && entrySawLine && now - lastSeenLine >= LINE_LOSS_MS) {
        stopMotorOutputs();
        entering = false;
        motion = Motion::Idle;
        startScanAt(SCAN_ANGLES[scanIndex]);
        Serial.println(F("ENTRY,LINE_LOST"));
        return;
    }
    driveForwardOnLine();
}

void updateScan(unsigned long now) {
    if (now - aimedAt < SENSOR_SETTLE_MS || now - lastPing < PING_INTERVAL_MS) {
        return;
    }
    lastPing = now;
    samples[sampleCount++] = measureDistance();
    if (sampleCount < 3) {
        return;
    }

    byte valid = 0;
    float lowest = 0;
    float highest = 0;
    float total = 0;
    for (float sample : samples) {
        if (sample >= 0) {
            lowest = valid ? min(lowest, sample) : sample;
            highest = max(highest, sample);
            total += sample;
            ++valid;
        }
    }

    const float nextClosest = valid == 3 ? total - lowest - highest : highest;
    const bool dependable = valid >= 2 && nextClosest - lowest <= max(3.0f, lowest * 0.12f);
    if (motion == Motion::CheckingTurn) {
        if (!dependable || lowest < MIN_TURN_CLEARANCE_CM) {
            motion = Motion::Idle;
            if (dependable) {
                Serial.print(F("TURN,BLOCKED,"));
                Serial.println(lowest, 1);
            } else {
                Serial.println(F("TURN,UNRELIABLE"));
            }
            startScanAt(SCAN_ANGLES[scanIndex]);
        } else if (!turnSideChecked) {
            turnSideChecked = true;
            startScanAt(requestedTurn == 'L' ? 180 : 0);
        } else {
            startTurn(requestedTurn);
        }
        return;
    }

    if (motion == Motion::Checking) {
        // Use the closest echo for movement, with at least two valid pings.
        const float clearance = valid >= 2 ? lowest : -1.0f;
        if (valid >= 2 && !dependable) {
            printRadarReading(-1.0f);
            motion = Motion::Idle;
            entering = false;
            Serial.println(F("MOVE,UNSTABLE"));
        } else {
            printRadarReading(clearance);
            checkFrontAndMove(clearance);
        }
        if (motion == Motion::Idle) {
            startScanAt(SCAN_ANGLES[scanIndex]);
        }
        return;
    } else {
        // With three valid pings, discard the nearest and farthest outliers.
        const bool echoesAgree = highest - lowest <= max(3.0f, lowest * 0.12f);
        const float distance = valid == 3 ? total - lowest - highest :
                               (valid == 2 && echoesAgree ? total / 2 : -1.0f);
        if (radarAngle == 180) {
            leftWallCm = distance;
            leftWallAt = now;
        } else if (radarAngle == 0) {
            rightWallCm = distance;
            rightWallAt = now;
        }
        printRadarReading(distance);
    }

    scanIndex = (scanIndex + 1) % (sizeof(SCAN_ANGLES) / sizeof(SCAN_ANGLES[0]));
    startScanAt(SCAN_ANGLES[scanIndex]);
}

void loop() {
    const unsigned long now = millis();
    checkMovingClearance();
    updateMotors(now);
    handleCommand();
    updateLine(millis());

    if (motion == Motion::Idle || motion == Motion::Checking || motion == Motion::CheckingTurn) {
        if (now - lastEncoderReport >= ENCODER_REPORT_INTERVAL_MS) {
            lastEncoderReport = now;
            reportEncoderTicks();
            Serial.print(F("LINE,"));
            Serial.println(lineMask);
        }
        // A command may have just set aimedAt, so use a fresh timestamp.
        updateScan(millis());
    }
}
