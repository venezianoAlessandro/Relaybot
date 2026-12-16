#include <Arduino.h>

// ============================================================================
// 1. HARDWARE PINOUT (Matches verified wiring table)
// ============================================================================

constexpr int SENSOR_COUNT = 8;

// Ordered LEFT to RIGHT when viewing the robot from above facing forward.
// Pinout specifies D1 (A0) to D8 (A7) runs right-to-left, so A7 is far-left.
constexpr uint8_t LINE_SENSOR_PINS[SENSOR_COUNT] = {
    A7, A6, A5, A4, A3, A2, A1, A0
};

// Motor driver PWM pins
constexpr uint8_t RIGHT_FWD_PIN = 3;
constexpr uint8_t RIGHT_REV_PIN = 5;
constexpr uint8_t LEFT_FWD_PIN  = 6;
constexpr uint8_t LEFT_REV_PIN  = 9;  // Uses Timer1 -> do NOT include Servo.h

// Gripper servo pin (driven via manual 50 Hz software pulses to preserve Pin 9 PWM)
constexpr uint8_t GRIPPER_PIN = 4;

// Wheel rotation sensors (Port B: Pin 10 = PB2/PCINT2, Pin 11 = PB3/PCINT3)
constexpr uint8_t LEFT_ENC_PIN  = 10;
constexpr uint8_t RIGHT_ENC_PIN = 11;

// Note: Pins 2 and 8 are free for a future SoftwareSerial HC-12 wireless link.

// ============================================================================
// 2. TUNABLE CONFIGURATION
// ============================================================================

// --- Sensor polarity & calibration ---
constexpr bool BLACK_READS_HIGH = true;       // Set false if Serial shows lower readings on black
constexpr int  DEFAULT_THRESHOLD = 600;       // Fallback if a sensor sees no contrast during calibration
constexpr int  CALIB_MIN_CONTRAST = 150;      // Minimum (max - min) range for a valid sensor calibration

constexpr unsigned long CALIB_MIN_MS          = 450;   // Minimum time to pass through zebra bars
constexpr unsigned long CALIB_MAX_MS          = 2500;  // Safety cap for calibration phase
constexpr unsigned long CALIB_LINE_CONFIRM_MS = 80;    // Time on single lead-in line to finish calibration

// --- Gripper servo timing ---
constexpr unsigned int  GRIPPER_OPEN_US   = 1900;
constexpr unsigned int  GRIPPER_CLOSED_US = 900;
constexpr unsigned long GRIPPER_PERIOD_US = 20000;
constexpr unsigned long GRIPPER_MOVE_MS   = 700;

// --- Motor speeds & wheel balance ---
// Start with modest speeds for reliability; raise gradually once tuned.
constexpr int CALIB_SPEED        = 155;
constexpr int APPROACH_SPEED     = 160;
constexpr int MAZE_BASE_SPEED    = 170;
constexpr int DEADEND_CHECK_SPD  = 130;
constexpr int MIN_FOLLOW_SPEED   = 60;
constexpr int MAX_MOTOR_SPEED    = 255;

// Static PWM trim for open-loop / line-following compensation if one motor is weaker
constexpr int LEFT_MOTOR_TRIM    = 15;
constexpr int RIGHT_MOTOR_TRIM   = 0;

// Encoder straight-line balancing
constexpr bool USE_ENCODERS      = true;
constexpr int  ENCODER_KP        = 6;         // PWM adjustment per tick difference
constexpr int  ENCODER_MAX_ADJ   = 45;        // Max PWM correction from encoders

// --- Line-following PD controller ---
constexpr float LINE_KP = 22.0f;
constexpr float LINE_KD = 10.0f;
constexpr unsigned long DERIVATIVE_DT_MS = 10;

// --- Pickup sequence tuning ---
constexpr int WIDE_BLACK_MIN_SENSORS           = 6;    // >= 6 sensors = wide bar, T-junction, or black square
constexpr unsigned long PICKUP_CONFIRM_MS      = 160;  // Wide black hold to confirm pickup square
constexpr unsigned long PICKUP_ADVANCE_MS      = 220;  // Forward pull after grabbing so wheels center on square
constexpr unsigned long PICKUP_MIN_TURN_MS     = 350;  // Rotate past top arrow/square before catching left line

// --- Maze navigation & exit detection ---
enum TurnDirection : int8_t {
    TURN_LEFT  = -1,
    TURN_NONE  =  0,
    TURN_RIGHT =  1
};

constexpr TurnDirection PREFERRED_TURN   = TURN_RIGHT; // Right-hand rule avoids the first left dead end
constexpr TurnDirection U_TURN_DIRECTION = TURN_RIGHT;

constexpr int TURN_SPEED_LEFT   = 210;
constexpr int TURN_SPEED_RIGHT  = 200;
constexpr unsigned long TURN_KICK_MS = 100;   // Short full-power pulse to overcome static friction

constexpr unsigned long WIDE_BLACK_CONFIRM_MS  = 40;   // Debounce wide black in maze
constexpr unsigned long EXIT_VERIFY_ADVANCE_MS = 180;  // Cross a tape junction (~2 cm) but stay inside exit square (~10 cm)
constexpr unsigned long BRANCH_CONFIRM_MS      = 45;   // Debounce 90-deg left/right branch
constexpr unsigned long BRANCH_ADVANCE_MS      = 170;  // Move wheels over corner before turning
constexpr unsigned long DEADEND_CONFIRM_MS     = 100;  // Debounce all-white before U-turn
constexpr unsigned long EDGE_MEMORY_MS         = 350;  // Recover missed sharp corners

constexpr unsigned long TURN_PAUSE_MS          = 100;  // Brief stop before pivoting to prevent skidding
constexpr unsigned long NORMAL_MIN_TURN_MS     = 180;  // Prevent stopping immediately on current line
constexpr unsigned long UTURN_MIN_TURN_MS      = 300;  // Clear dead-end tip before looking for return line
constexpr unsigned long TURN_TIMEOUT_MS        = 2500;
constexpr unsigned long UTURN_TIMEOUT_MS       = 4000;

constexpr unsigned long STRAIGHT_IGNORE_MS     = 250;  // Ignore re-detecting a junction after going straight
constexpr unsigned long POST_TURN_IGNORE_MS    = 150;  // Settle onto new line after completing a turn

// --- Diagnostics ---
// Set true during bench testing to stream raw sensor values every 250 ms
constexpr bool DEBUG_PRINT_SENSORS = false;

// ============================================================================
// 3. STATE DEFINITIONS & RUNTIME VARIABLES
// ============================================================================

enum GripperState : uint8_t {
    GRIPPER_OPEN,
    GRIPPER_CLOSED
};

enum RobotState : uint8_t {
    STATE_WAIT_FOR_START,
    STATE_CALIBRATE_ZEBRA,
    STATE_APPROACH_PICKUP,
    STATE_PICKUP_CLOSE,
    STATE_PICKUP_ADVANCE,
    STATE_PICKUP_TURN_LEFT,
    STATE_MAZE_FOLLOW,
    STATE_MAZE_VERIFY_WIDE_BLACK,
    STATE_MAZE_VERIFY_BRANCH,
    STATE_MAZE_PAUSE_BEFORE_TURN,
    STATE_MAZE_TURN,
    STATE_RELEASE_AND_STOP
};

constexpr int SENSOR_WEIGHTS[SENSOR_COUNT] = { -7, -5, -3, -1, 1, 3, 5, 7 };

// Sensor arrays
int sensorRaw[SENSOR_COUNT];
int sensorMin[SENSOR_COUNT];
int sensorMax[SENSOR_COUNT];
int sensorThreshold[SENSOR_COUNT];
uint8_t sensorOnBlack[SENSOR_COUNT];
int blackSensorCount = 0;

// State machine tracking
RobotState currentState = STATE_WAIT_FOR_START;
unsigned long stateStartMs = 0;

// Gripper state
GripperState gripperState = GRIPPER_OPEN;
unsigned long lastGripperPulseUs = 0;

// Encoder counters (updated in ISR)
volatile unsigned long leftEncoderTicks  = 0;
volatile unsigned long rightEncoderTicks = 0;
volatile uint8_t lastPortBState = 0;
bool encodersHealthy = USE_ENCODERS;

// Line-following PD state
float lastLineError = 0.0f;
unsigned long lastDerivativeMs = 0;

// Calibration / pickup / maze debounce timers
bool calibLineTimerActive = false;
unsigned long calibLineStartMs = 0;

bool pickupSquareTimerActive = false;
unsigned long pickupSquareStartMs = 0;

bool wideBlackTimerActive = false;
unsigned long wideBlackStartMs = 0;

bool branchTimerActive = false;
unsigned long branchStartMs = 0;
TurnDirection pendingBranchDir = TURN_NONE;

bool deadEndTimerActive = false;
unsigned long deadEndStartMs = 0;

TurnDirection lastEdgeHint = TURN_NONE;
unsigned long lastEdgeHintMs = 0;
unsigned long ignoreJunctionsUntilMs = 0;

// Active turn parameters
TurnDirection activeTurnDir = TURN_RIGHT;
bool turnWaitForClear = false;
bool turnLineCleared  = false;
unsigned long activeTurnMinMs = NORMAL_MIN_TURN_MS;
unsigned long activeTurnTimeoutMs = TURN_TIMEOUT_MS;

// Debug print timer
unsigned long lastDebugPrintMs = 0;

// ============================================================================
// 4. ENCODER INTERRUPTS (ATmega328P Port B: Pins 10 & 11)
// ============================================================================

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
ISR(PCINT0_vect) {
    uint8_t currentPortB = PINB;
    uint8_t changed = currentPortB ^ lastPortBState;
    lastPortBState = currentPortB;

    if (changed & (1 << PB2)) {
        leftEncoderTicks++;
    }
    if (changed & (1 << PB3)) {
        rightEncoderTicks++;
    }
}
#endif

void initEncoders() {
    pinMode(LEFT_ENC_PIN, INPUT_PULLUP);
    pinMode(RIGHT_ENC_PIN, INPUT_PULLUP);

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
    noInterrupts();
    lastPortBState = PINB;
    PCICR  |= (1 << PCIE0);                     // Enable Pin Change Interrupts on Port B
    PCMSK0 |= (1 << PCINT2) | (1 << PCINT3);    // Enable Pin 10 (PB2) and Pin 11 (PB3)
    interrupts();
#else
    encodersHealthy = false;
#endif
}

void resetEncoders() {
    noInterrupts();
    leftEncoderTicks = 0;
    rightEncoderTicks = 0;
    interrupts();
}

void readEncoders(unsigned long &leftOut, unsigned long &rightOut) {
    noInterrupts();
    leftOut = leftEncoderTicks;
    rightOut = rightEncoderTicks;
    interrupts();
}

// ============================================================================
// 5. MOTOR & GRIPPER DRIVERS
// ============================================================================

void setSingleMotor(uint8_t fwdPin, uint8_t revPin, int speed) {
    speed = constrain(speed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
    if (speed > 0) {
        analogWrite(fwdPin, speed);
        analogWrite(revPin, 0);
    } else if (speed < 0) {
        analogWrite(fwdPin, 0);
        analogWrite(revPin, -speed);
    } else {
        analogWrite(fwdPin, 0);
        analogWrite(revPin, 0);
    }
}

void setMotors(int leftSpeed, int rightSpeed) {
    setSingleMotor(LEFT_FWD_PIN, LEFT_REV_PIN, leftSpeed);
    setSingleMotor(RIGHT_FWD_PIN, RIGHT_REV_PIN, rightSpeed);
}

void stopMotors() {
    setMotors(0, 0);
}

void driveStraightBalanced(int baseSpeed) {
    int leftSpeed  = baseSpeed + LEFT_MOTOR_TRIM;
    int rightSpeed = baseSpeed + RIGHT_MOTOR_TRIM;

    if (encodersHealthy) {
        unsigned long lTicks = 0;
        unsigned long rTicks = 0;
        readEncoders(lTicks, rTicks);

        // Auto-fallback if one encoder produces pulses while the other stays stuck at 0
        if ((lTicks > 20 && rTicks == 0) || (rTicks > 20 && lTicks == 0)) {
            encodersHealthy = false;
            Serial.println(F("[WARN] One rotation sensor inactive; falling back to open-loop trim."));
        } else {
            long tickDiff = (long)lTicks - (long)rTicks;
            int adj = constrain((int)(tickDiff * ENCODER_KP), -ENCODER_MAX_ADJ, ENCODER_MAX_ADJ);
            leftSpeed  -= adj;
            rightSpeed += adj;
        }
    }

    leftSpeed  = constrain(leftSpeed, 0, MAX_MOTOR_SPEED);
    rightSpeed = constrain(rightSpeed, 0, MAX_MOTOR_SPEED);
    setMotors(leftSpeed, rightSpeed);
}

void drivePivot(TurnDirection dir, unsigned long elapsedMs) {
    int leftPower  = TURN_SPEED_LEFT;
    int rightPower = TURN_SPEED_RIGHT;

    if (elapsedMs < TURN_KICK_MS) {
        leftPower  = MAX_MOTOR_SPEED;
        rightPower = MAX_MOTOR_SPEED;
    }

    if (dir == TURN_RIGHT) {
        setMotors(leftPower, -rightPower);
    } else {
        setMotors(-leftPower, rightPower);
    }
}

void initGripper() {
    pinMode(GRIPPER_PIN, OUTPUT);
    digitalWrite(GRIPPER_PIN, LOW);
}

void setGripper(GripperState newState) {
    gripperState = newState;
}

void updateGripper() {
    unsigned long nowUs = micros();
    if (nowUs - lastGripperPulseUs < GRIPPER_PERIOD_US) {
        return;
    }
    lastGripperPulseUs = nowUs;

    unsigned int pulseUs = (gripperState == GRIPPER_OPEN)
        ? GRIPPER_OPEN_US
        : GRIPPER_CLOSED_US;

    digitalWrite(GRIPPER_PIN, HIGH);
    delayMicroseconds(pulseUs);
    digitalWrite(GRIPPER_PIN, LOW);
}

// ============================================================================
// 6. LINE SENSOR READING, CALIBRATION & PATTERN HELPERS
// ============================================================================

void initCalibrationBounds() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
        sensorMin[i] = 1023;
        sensorMax[i] = 0;
        sensorThreshold[i] = DEFAULT_THRESHOLD;
    }
}

void updateCalibrationSample() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
        int val = analogRead(LINE_SENSOR_PINS[i]);
        sensorRaw[i] = val;
        if (val < sensorMin[i]) sensorMin[i] = val;
        if (val > sensorMax[i]) sensorMax[i] = val;
    }
}

bool allSensorsHaveContrast() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if ((sensorMax[i] - sensorMin[i]) < CALIB_MIN_CONTRAST) {
            return false;
        }
    }
    return true;
}

void computeThresholdsFromBounds() {
    long validSum = 0;
    int validCount = 0;

    for (int i = 0; i < SENSOR_COUNT; i++) {
        if ((sensorMax[i] - sensorMin[i]) >= CALIB_MIN_CONTRAST) {
            sensorThreshold[i] = (sensorMin[i] + sensorMax[i]) / 2;
            validSum += sensorThreshold[i];
            validCount++;
        } else {
            sensorThreshold[i] = -1; // Mark for fallback fill
        }
    }

    int fallback = (validCount > 0) ? (int)(validSum / validCount) : DEFAULT_THRESHOLD;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (sensorThreshold[i] < 0) {
            sensorThreshold[i] = fallback;
        }
    }
}

void evaluateSensorStatesFromRaw() {
    blackSensorCount = 0;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        bool isBlack = BLACK_READS_HIGH
            ? (sensorRaw[i] > sensorThreshold[i])
            : (sensorRaw[i] < sensorThreshold[i]);

        sensorOnBlack[i] = isBlack ? 1 : 0;
        if (isBlack) {
            blackSensorCount++;
        }
    }
}

void readSensors() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
        sensorRaw[i] = analogRead(LINE_SENSOR_PINS[i]);
    }
    evaluateSensorStatesFromRaw();
}

bool allWhite() {
    return blackSensorCount == 0;
}

bool isWideBlack() {
    return blackSensorCount >= WIDE_BLACK_MIN_SENSORS;
}

bool centerOnLine() {
    return sensorOnBlack[3] || sensorOnBlack[4];
}

bool turnZoneOnLine() {
    return sensorOnBlack[2] || sensorOnBlack[3] || sensorOnBlack[4] || sensorOnBlack[5];
}

bool isCleanCenterLine() {
    return !sensorOnBlack[0] && !sensorOnBlack[7] && centerOnLine() && (blackSensorCount <= 4);
}

bool rightBranchDetected() {
    return !sensorOnBlack[0] && !sensorOnBlack[1] &&
            sensorOnBlack[4] &&  sensorOnBlack[5] &&
            sensorOnBlack[6] &&  sensorOnBlack[7];
}

bool leftBranchDetected() {
    return  sensorOnBlack[0] &&  sensorOnBlack[1] &&
            sensorOnBlack[2] &&  sensorOnBlack[3] &&
           !sensorOnBlack[6] && !sensorOnBlack[7];
}

void updateEdgeHint() {
    if (sensorOnBlack[6] && sensorOnBlack[7] && !sensorOnBlack[0]) {
        lastEdgeHint = TURN_RIGHT;
        lastEdgeHintMs = millis();
    } else if (sensorOnBlack[0] && sensorOnBlack[1] && !sensorOnBlack[7]) {
        lastEdgeHint = TURN_LEFT;
        lastEdgeHintMs = millis();
    }
}

void followLinePD(int baseSpeed) {
    int weightedSum = 0;
    int activeCount = 0;

    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (sensorOnBlack[i]) {
            weightedSum += SENSOR_WEIGHTS[i];
            activeCount++;
        }
    }

    if (activeCount == 0) {
        driveStraightBalanced(baseSpeed);
        return;
    }

    float error = (float)weightedSum / (float)activeCount;

    static float derivative = 0.0f;
    unsigned long now = millis();
    if (now - lastDerivativeMs >= DERIVATIVE_DT_MS) {
        derivative = error - lastLineError;
        lastLineError = error;
        lastDerivativeMs = now;
    }

    float correction = (LINE_KP * error) + (LINE_KD * derivative);

    int leftSpeed  = (int)(baseSpeed + LEFT_MOTOR_TRIM  + correction);
    int rightSpeed = (int)(baseSpeed + RIGHT_MOTOR_TRIM - correction);

    leftSpeed  = constrain(leftSpeed,  MIN_FOLLOW_SPEED, MAX_MOTOR_SPEED);
    rightSpeed = constrain(rightSpeed, MIN_FOLLOW_SPEED, MAX_MOTOR_SPEED);

    setMotors(leftSpeed, rightSpeed);
}

// ============================================================================
// 7. STATE TRANSITION & DIAGNOSTIC HELPERS
// ============================================================================

void resetMazeTimers() {
    wideBlackTimerActive = false;
    branchTimerActive = false;
    deadEndTimerActive = false;
    pendingBranchDir = TURN_NONE;
}

void enterState(RobotState nextState, const __FlashStringHelper *label) {
    currentState = nextState;
    stateStartMs = millis();
    Serial.print(F("[STATE] "));
    Serial.println(label);
}

void startMazeTurn(TurnDirection dir, bool waitForClear, unsigned long minMs, unsigned long timeoutMs) {
    activeTurnDir = dir;
    turnWaitForClear = waitForClear;
    turnLineCleared = !waitForClear;
    activeTurnMinMs = minMs;
    activeTurnTimeoutMs = timeoutMs;

    resetMazeTimers();
    lastEdgeHint = TURN_NONE;
    stopMotors();
    enterState(STATE_MAZE_PAUSE_BEFORE_TURN, F("MAZE_PAUSE_BEFORE_TURN"));
}

void printCalibrationReport() {
    Serial.println(F("--- Calibration Complete (Left A7 -> Right A0) ---"));
    for (int i = 0; i < SENSOR_COUNT; i++) {
        Serial.print(F("S"));
        Serial.print(i);
        Serial.print(F(" min="));
        Serial.print(sensorMin[i]);
        Serial.print(F(" max="));
        Serial.print(sensorMax[i]);
        Serial.print(F(" thr="));
        Serial.println(sensorThreshold[i]);
    }
    unsigned long lTicks = 0, rTicks = 0;
    readEncoders(lTicks, rTicks);
    Serial.print(F("Calibration encoder ticks: L="));
    Serial.print(lTicks);
    Serial.print(F(" R="));
    Serial.println(rTicks);
}

void debugPrintSensorsIfEnabled() {
    if (!DEBUG_PRINT_SENSORS) return;

    unsigned long now = millis();
    if (now - lastDebugPrintMs < 250) return;
    lastDebugPrintMs = now;

    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (i > 0) Serial.print('\t');
        Serial.print(sensorRaw[i]);
    }
    Serial.print(F(" | blk="));
    Serial.println(blackSensorCount);
}

// ============================================================================
// 8. STATE HANDLERS
// ============================================================================

void handleWaitForStart() {
    // Future HC-12 wireless start hook: wait for start command here before transitioning.
    initCalibrationBounds();
    calibLineTimerActive = false;
    resetEncoders();
    enterState(STATE_CALIBRATE_ZEBRA, F("CALIBRATE_ZEBRA"));
}

void handleCalibrateZebra() {
    driveStraightBalanced(CALIB_SPEED);
    updateCalibrationSample();

    unsigned long elapsed = millis() - stateStartMs;

    // Once all sensors have valid black/white contrast and min time elapsed,
    // wait for the single center lead-in line after the zebra bars.
    if (elapsed >= CALIB_MIN_MS && allSensorsHaveContrast()) {
        computeThresholdsFromBounds();
        evaluateSensorStatesFromRaw();

        if (isCleanCenterLine()) {
            if (!calibLineTimerActive) {
                calibLineTimerActive = true;
                calibLineStartMs = millis();
            } else if (millis() - calibLineStartMs >= CALIB_LINE_CONFIRM_MS) {
                printCalibrationReport();
                pickupSquareTimerActive = false;
                lastLineError = 0.0f;
                enterState(STATE_APPROACH_PICKUP, F("APPROACH_PICKUP"));
                return;
            }
        } else {
            calibLineTimerActive = false;
        }
    }

    // Safety fallback so calibration always finishes
    if (elapsed >= CALIB_MAX_MS) {
        computeThresholdsFromBounds();
        Serial.println(F("[WARN] Calibration reached max time; proceeding with recorded bounds."));
        printCalibrationReport();
        pickupSquareTimerActive = false;
        lastLineError = 0.0f;
        enterState(STATE_APPROACH_PICKUP, F("APPROACH_PICKUP"));
    }
}

void handleApproachPickup() {
    readSensors();

    if (isWideBlack()) {
        if (!pickupSquareTimerActive) {
            pickupSquareTimerActive = true;
            pickupSquareStartMs = millis();
            resetEncoders();
        }
        driveStraightBalanced(APPROACH_SPEED);

        if (millis() - pickupSquareStartMs >= PICKUP_CONFIRM_MS) {
            pickupSquareTimerActive = false;
            stopMotors();
            setGripper(GRIPPER_CLOSED);
            enterState(STATE_PICKUP_CLOSE, F("PICKUP_CLOSE"));
        }
        return;
    }

    pickupSquareTimerActive = false;
    followLinePD(APPROACH_SPEED);
}

void handlePickupClose() {
    stopMotors();
    if (millis() - stateStartMs >= GRIPPER_MOVE_MS) {
        resetEncoders();
        enterState(STATE_PICKUP_ADVANCE, F("PICKUP_ADVANCE"));
    }
}

void handlePickupAdvance() {
    driveStraightBalanced(APPROACH_SPEED);

    if (millis() - stateStartMs >= PICKUP_ADVANCE_MS) {
        stopMotors();
        enterState(STATE_PICKUP_TURN_LEFT, F("PICKUP_TURN_LEFT"));
    }
}

void handlePickupTurnLeft() {
    readSensors();
    unsigned long elapsed = millis() - stateStartMs;

    if (elapsed >= TURN_TIMEOUT_MS) {
        stopMotors();
        Serial.println(F("[WARN] Pickup left turn timeout; entering maze."));
        resetMazeTimers();
        ignoreJunctionsUntilMs = millis() + POST_TURN_IGNORE_MS;
        enterState(STATE_MAZE_FOLLOW, F("MAZE_FOLLOW"));
        return;
    }

    // Wait past minimum turn time (clearing square and painted arrow),
    // then snap onto the narrow maze entry line.
    if (elapsed >= PICKUP_MIN_TURN_MS && isCleanCenterLine()) {
        stopMotors();
        resetMazeTimers();
        lastEdgeHint = TURN_NONE;
        lastLineError = 0.0f;
        ignoreJunctionsUntilMs = millis() + POST_TURN_IGNORE_MS;
        enterState(STATE_MAZE_FOLLOW, F("MAZE_FOLLOW"));
        return;
    }

    drivePivot(TURN_LEFT, elapsed);
}

void handleMazeFollow() {
    readSensors();
    unsigned long now = millis();

    // Brief cooldown after going straight or completing a turn
    if (now < ignoreJunctionsUntilMs) {
        followLinePD(MAZE_BASE_SPEED);
        return;
    }

    updateEdgeHint();

    // 1. Wide black -> could be T-junction, 4-way crossroad, or EXIT square
    if (isWideBlack()) {
        branchTimerActive = false;
        deadEndTimerActive = false;

        if (!wideBlackTimerActive) {
            wideBlackTimerActive = true;
            wideBlackStartMs = now;
            resetEncoders();
        }
        driveStraightBalanced(MAZE_BASE_SPEED);

        if (now - wideBlackStartMs >= WIDE_BLACK_CONFIRM_MS) {
            wideBlackTimerActive = false;
            resetEncoders();
            enterState(STATE_MAZE_VERIFY_WIDE_BLACK, F("MAZE_VERIFY_WIDE_BLACK"));
        }
        return;
    }
    wideBlackTimerActive = false;

    // 2. Single-side 90-degree branch or corner
    TurnDirection detectedDir = TURN_NONE;
    if (rightBranchDetected()) {
        detectedDir = TURN_RIGHT;
    } else if (leftBranchDetected()) {
        detectedDir = TURN_LEFT;
    }

    if (detectedDir != TURN_NONE) {
        deadEndTimerActive = false;

        if (!branchTimerActive || detectedDir != pendingBranchDir) {
            branchTimerActive = true;
            pendingBranchDir = detectedDir;
            branchStartMs = now;
            resetEncoders();
        }
        driveStraightBalanced(MAZE_BASE_SPEED);

        if (now - branchStartMs >= BRANCH_CONFIRM_MS) {
            branchTimerActive = false;
            resetEncoders();
            enterState(STATE_MAZE_VERIFY_BRANCH, F("MAZE_VERIFY_BRANCH"));
        }
        return;
    }
    branchTimerActive = false;

    // 3. All white -> missed sharp corner or dead end
    if (allWhite()) {
        if (lastEdgeHint != TURN_NONE && (now - lastEdgeHintMs <= EDGE_MEMORY_MS)) {
            TurnDirection recoveryDir = lastEdgeHint;
            lastEdgeHint = TURN_NONE;
            Serial.println(F("[MAZE] Missed corner recovery"));
            startMazeTurn(recoveryDir, false, 120, TURN_TIMEOUT_MS);
            return;
        }

        if (!deadEndTimerActive) {
            deadEndTimerActive = true;
            deadEndStartMs = now;
            resetEncoders();
        }
        driveStraightBalanced(DEADEND_CHECK_SPD);

        if (now - deadEndStartMs >= DEADEND_CONFIRM_MS) {
            Serial.println(F("[MAZE] Dead end -> U-turn"));
            startMazeTurn(U_TURN_DIRECTION, false, UTURN_MIN_TURN_MS, UTURN_TIMEOUT_MS);
        }
        return;
    }
    deadEndTimerActive = false;

    // 4. Normal line following
    followLinePD(MAZE_BASE_SPEED);
}

void handleMazeVerifyWideBlack() {
    driveStraightBalanced(MAZE_BASE_SPEED);

    if (millis() - stateStartMs < EXIT_VERIFY_ADVANCE_MS) {
        return;
    }

    readSensors();

    // Still wide black after crossing a tape width -> confirmed EXIT black square!
    if (isWideBlack()) {
        stopMotors();
        setGripper(GRIPPER_OPEN);
        enterState(STATE_RELEASE_AND_STOP, F("RELEASE_AND_STOP (EXIT FOUND)"));
        return;
    }

    // Otherwise it was a T-junction or 4-way crossroad, and the wheels are now centered on it.
    bool lineAhead = turnZoneOnLine();
    Serial.println(lineAhead ? F("[MAZE] 4-way crossroad") : F("[MAZE] T-junction"));
    startMazeTurn(PREFERRED_TURN, lineAhead, NORMAL_MIN_TURN_MS, TURN_TIMEOUT_MS);
}

void handleMazeVerifyBranch() {
    driveStraightBalanced(MAZE_BASE_SPEED);

    if (millis() - stateStartMs < BRANCH_ADVANCE_MS) {
        return;
    }

    readSensors();

    // Safety check: crooked approach onto the exit black square
    if (isWideBlack()) {
        stopMotors();
        setGripper(GRIPPER_OPEN);
        enterState(STATE_RELEASE_AND_STOP, F("RELEASE_AND_STOP (EXIT FOUND)"));
        return;
    }

    bool lineAhead = turnZoneOnLine();

    if (pendingBranchDir == PREFERRED_TURN) {
        Serial.println(F("[MAZE] Preferred branch -> turning"));
        startMazeTurn(pendingBranchDir, lineAhead, NORMAL_MIN_TURN_MS, TURN_TIMEOUT_MS);
    } else if (lineAhead) {
        Serial.println(F("[MAZE] Non-preferred branch with line ahead -> straight"));
        resetMazeTimers();
        lastEdgeHint = TURN_NONE;
        ignoreJunctionsUntilMs = millis() + STRAIGHT_IGNORE_MS;
        enterState(STATE_MAZE_FOLLOW, F("MAZE_FOLLOW"));
    } else {
        Serial.println(F("[MAZE] Forced 90-deg corner -> turning"));
        startMazeTurn(pendingBranchDir, false, NORMAL_MIN_TURN_MS, TURN_TIMEOUT_MS);
    }
}

void handleMazePauseBeforeTurn() {
    stopMotors();
    if (millis() - stateStartMs >= TURN_PAUSE_MS) {
        enterState(STATE_MAZE_TURN, F("MAZE_TURN"));
    }
}

void handleMazeTurn() {
    readSensors();
    unsigned long elapsed = millis() - stateStartMs;

    if (elapsed >= activeTurnTimeoutMs) {
        stopMotors();
        Serial.println(F("[WARN] Turn timeout; resuming line follow."));
        resetMazeTimers();
        ignoreJunctionsUntilMs = millis() + POST_TURN_IGNORE_MS;
        enterState(STATE_MAZE_FOLLOW, F("MAZE_FOLLOW"));
        return;
    }

    if (!turnLineCleared) {
        if (!turnZoneOnLine()) {
            turnLineCleared = true;
        }
    } else if (elapsed >= activeTurnMinMs && centerOnLine()) {
        stopMotors();
        resetMazeTimers();
        lastEdgeHint = TURN_NONE;
        lastLineError = 0.0f;
        ignoreJunctionsUntilMs = millis() + POST_TURN_IGNORE_MS;
        enterState(STATE_MAZE_FOLLOW, F("MAZE_FOLLOW"));
        return;
    }

    drivePivot(activeTurnDir, elapsed);
}

void handleReleaseAndStop() {
    stopMotors();
    // Stay halted permanently while loop() continues pulsing the gripper open.
}

// ============================================================================
// 9. ARDUINO SETUP & MAIN LOOP
// ============================================================================

void setup() {
    Serial.begin(115200);
    Serial.println(F("=== Relaybot Maze Program Starting ==="));

    pinMode(RIGHT_FWD_PIN, OUTPUT);
    pinMode(RIGHT_REV_PIN, OUTPUT);
    pinMode(LEFT_FWD_PIN,  OUTPUT);
    pinMode(LEFT_REV_PIN,  OUTPUT);
    stopMotors();

    initEncoders();
    initGripper();

    // Open gripper fully on startup
    setGripper(GRIPPER_OPEN);
    unsigned long openStart = millis();
    while (millis() - openStart < GRIPPER_MOVE_MS) {
        updateGripper();
    }

    enterState(STATE_WAIT_FOR_START, F("WAIT_FOR_START"));
}

void loop() {
    // Keep software servo pulses active in every state
    updateGripper();

    switch (currentState) {
        case STATE_WAIT_FOR_START:         handleWaitForStart();         break;
        case STATE_CALIBRATE_ZEBRA:        handleCalibrateZebra();       break;
        case STATE_APPROACH_PICKUP:        handleApproachPickup();       break;
        case STATE_PICKUP_CLOSE:           handlePickupClose();          break;
        case STATE_PICKUP_ADVANCE:         handlePickupAdvance();        break;
        case STATE_PICKUP_TURN_LEFT:       handlePickupTurnLeft();       break;
        case STATE_MAZE_FOLLOW:            handleMazeFollow();           break;
        case STATE_MAZE_VERIFY_WIDE_BLACK: handleMazeVerifyWideBlack();  break;
        case STATE_MAZE_VERIFY_BRANCH:     handleMazeVerifyBranch();     break;
        case STATE_MAZE_PAUSE_BEFORE_TURN: handleMazePauseBeforeTurn();  break;
        case STATE_MAZE_TURN:              handleMazeTurn();             break;
        case STATE_RELEASE_AND_STOP:       handleReleaseAndStop();       break;
    }

    debugPrintSensorsIfEnabled();
}