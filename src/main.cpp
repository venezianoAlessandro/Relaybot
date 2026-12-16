#include <Arduino.h>

<<<<<<< HEAD
// ============================================================================
// SHARED HARDWARE
// ============================================================================

// =============================================
// SENSORS
// =============================================
=======
constexpr int RIGHT_FORWARD_PIN = 3;
constexpr int RIGHT_REVERSE_PIN = 5;
constexpr int LEFT_FORWARD_PIN = 6;
constexpr int LEFT_REVERSE_PIN = 9;
constexpr int SENSOR_COUNT = 8;
constexpr int lineSensors[SENSOR_COUNT] = {
  A7, A6, A5, A4, A3, A2, A1, A0
};
constexpr int LINE_THRESHOLD = 800;  
constexpr bool BLACK_READS_LOW = false; 
constexpr bool A7_IS_LEFT = false;      
constexpr int TRIG_PIN = 12;
constexpr int ECHO_PIN = 13;
constexpr float GRIP_DISTANCE_CM = 7.0f;
constexpr int EXIT_RIGHT_PWM = 180;
constexpr int EXIT_LEFT_PWM = 205;
constexpr unsigned long EXIT_MS = 3000;
constexpr int APPROACH_RIGHT_PWM = 180;
constexpr int APPROACH_LEFT_PWM = 205;
constexpr unsigned long FORWARD_WT_MS = 900; //AFTER IT PICK UP THE TOKEN IT GOES A LITTLE BIT FOWARD
constexpr unsigned long APPROACH_TIMEOUT_MS = 5000;
constexpr unsigned long TURN_LEFT_MS = 860;


enum GripperState { OPEN, CLOSED };

constexpr int GRIPPER_PIN = 4;
constexpr unsigned int OPEN_PULSE_US = 1900;
constexpr unsigned int CLOSED_PULSE_US = 900;
constexpr unsigned long PWM_PERIOD_US = 20000;
constexpr unsigned long GRIPPER_MOVE_MS = 700;

GripperState currentGripperState = OPEN;
unsigned long lastPulseTime = 0;


unsigned long approachStartMs = 0;
unsigned long lastRangeMs = 0;
bool haveRange = false;
bool canAdvance = false;
bool finished = false;
int closeReadings = 0;

void setGripper(GripperState newState);

void initGripper() {
  pinMode(GRIPPER_PIN, OUTPUT);
  digitalWrite(GRIPPER_PIN, LOW);
}

void setGripper(GripperState newState) {
  currentGripperState = newState;
}

void updateGripper() {
  const unsigned long now = micros();
  if (now - lastPulseTime < PWM_PERIOD_US) return;

  lastPulseTime = now;
  const unsigned int pulseWidth =
      (currentGripperState == OPEN) ? OPEN_PULSE_US : CLOSED_PULSE_US;

  digitalWrite(GRIPPER_PIN, HIGH);
  delayMicroseconds(pulseWidth);
  digitalWrite(GRIPPER_PIN, LOW);
}

void waitWithGripper(unsigned long durationMs) {
  const unsigned long start = millis();
  while (millis() - start < durationMs) {
    updateGripper();
  }
}
float readDistanceCm() {
 
  const unsigned long previousPulse = lastPulseTime;
  while (lastPulseTime == previousPulse) {
    updateGripper();
  }

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const unsigned long duration = pulseIn(ECHO_PIN, HIGH, 12000);
  if (duration == 0) return -1.0f;

  return duration * 0.0343f / 2.0f;
}
>>>>>>> f795cec3b7b532a158544ce4c679673b29333345

constexpr int SENSOR_COUNT = 8;

constexpr int lineSensors[SENSOR_COUNT] = {
    A7, A6, A5, A4, A3, A2, A1, A0
};

// =============================================
// MOTOR PINS
// =============================================

constexpr byte RIGHT_FORWARD = 3;
constexpr byte RIGHT_BACKWARD = 5;
constexpr byte LEFT_FORWARD = 6;
constexpr byte LEFT_BACKWARD = 9;

// Parking code aliases
constexpr int RIGHT_FORWARD_PIN = RIGHT_FORWARD;
constexpr int RIGHT_REVERSE_PIN = RIGHT_BACKWARD;
constexpr int LEFT_FORWARD_PIN = LEFT_FORWARD;
constexpr int LEFT_REVERSE_PIN = LEFT_BACKWARD;

// =============================================
// MAIN MODE
// =============================================

enum RunMode {
    PARKING_MODE,
    MAZE_MODE
};

RunMode currentMode = PARKING_MODE;

// ============================================================================
// PARKING SETTINGS AND VARIABLES
// ============================================================================

// =============================================
// PARKING SETTINGS
// =============================================

constexpr int LINE_THRESHOLD = 800;
constexpr bool BLACK_READS_LOW = false;
constexpr bool A7_IS_LEFT = false;

constexpr int TRIG_PIN = 12;
constexpr int ECHO_PIN = 13;

constexpr float GRIP_DISTANCE_CM = 7.0f;

constexpr int EXIT_RIGHT_PWM = 180;
constexpr int EXIT_LEFT_PWM = 205;
constexpr unsigned long EXIT_MS = 3000;

constexpr int APPROACH_RIGHT_PWM = 180;
constexpr int APPROACH_LEFT_PWM = 205;

constexpr unsigned long FORWARD_WT_MS = 900;
constexpr unsigned long APPROACH_TIMEOUT_MS = 5000;
constexpr unsigned long TURN_LEFT_MS = 860;

// Parking detection settings
constexpr int SQUARE_MIN_SENSORS = 6;
constexpr unsigned long SQUARE_CONFIRM_MS = 200;
constexpr unsigned long PICKUP_EXTRA_MS = 0;
constexpr unsigned long EXIT_SEARCH_MS = 1500;

// =============================================
// GRIPPER
// =============================================

enum GripperState {
    OPEN,
    CLOSED
};

constexpr int GRIPPER_PIN = 4;
constexpr unsigned int OPEN_PULSE_US = 1900;
constexpr unsigned int CLOSED_PULSE_US = 900;
constexpr unsigned long PWM_PERIOD_US = 20000;
constexpr unsigned long GRIPPER_MOVE_MS = 700;

GripperState currentGripperState = OPEN;

unsigned long lastPulseTime = 0;

void setGripper(GripperState newState);
void drive(int right, int left);

// =============================================
// PARKING VARIABLES
// =============================================

unsigned long approachStartMs = 0;
unsigned long lastRangeMs = 0;

bool haveRange = false;
bool canAdvance = false;
bool finished = false;

int closeReadings = 0;

enum Phase {
    APPROACH,
    FIND_EXIT_LINE,
    CARRY,
    DONE
};

Phase parkingPhase = APPROACH;

bool timingSquare = false;

unsigned long squareStartMs = 0;
unsigned long exitSearchStartMs = 0;
unsigned long ultimaLeituraMs = 0;

// ============================================================================
// MAZE SETTINGS AND VARIABLES
// ============================================================================

// =============================================
// MAZE SENSOR SETTINGS
// =============================================

const int sensorWeights[SENSOR_COUNT] = {
    -7, -5, -3, -1, 1, 3, 5, 7
};

// Original calibrated thresholds
const int thresholds[SENSOR_COUNT] = {
    645, 694, 654, 632, 587, 606, 535, 510
};

int sensorValues[SENSOR_COUNT];
int sensorStates[SENSOR_COUNT];

// =============================================
// MAZE LINE FOLLOWING
// =============================================

<<<<<<< HEAD
const int RIGHT_BASE_SPEED = 170;
const int LEFT_BASE_SPEED = 225;
=======
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

const int OBSTACLE_DISTANCE = 10;  // Distance in cm

// =====================================
// OBSTACLE AVOIDANCE SETTINGS
// =====================================

// Movement durations (milliseconds)
const unsigned long AVOID_STOP_TIME = 200;
const unsigned long AVOID_CURVE_LEFT_TIME = 1000;   // used to be 400
const unsigned long AVOID_FORWARD_TIME = 800;       // 650 og
const unsigned long AVOID_CURVE_RIGHT_TIME = 1100;  // used ti be 450

// Speed multiplier relative to calibrated base speeds (1.0 = 100%)
const float AVOID_SPEED_SCALE = 1.0;

// Avoidance states
enum AvoidState {
  NOT_AVOIDING,
  AVOID_STOP,
  AVOID_CURVE_LEFT,
  AVOID_FORWARD,
  AVOID_CURVE_RIGHT,
  AVOID_FIND_LINE
};

AvoidState avoidState = NOT_AVOIDING;

unsigned long avoidStartTime = 0;

const byte RIGHT_FORWARD = 3;
const byte RIGHT_BACKWARD = 5;
const byte LEFT_FORWARD = 6;
const byte LEFT_BACKWARD = 9;

// Calibrated motor speeds
const int RIGHT_BASE_SPEED = 160;  // 170 OG
const int LEFT_BASE_SPEED = 235;   // 225 OG

// =====================================
// STEERING SETTINGS
// =====================================
>>>>>>> f795cec3b7b532a158544ce4c679673b29333345

const float CENTER_OFFSET = 2.0;
const float Kp = 20.0;

const int MAX_SPEED = 255;
const int MIN_SPEED = 70;

float linePosition = 0;
float error = 0;
float correction = 0;

int rightMotorSpeed = 0;
int leftMotorSpeed = 0;

// =============================================
// MAZE TURN SETTINGS
// =============================================

const int LEFT = -1;
const int RIGHT = 1;

// ---- Right-hand wall rule ----
// This side is ALWAYS taken at intersections.
// The other side is only taken when there is no line straight ahead.
// (Change to LEFT for a left-hand wall rule.)
const int PREFERRED_TURN = RIGHT;

// Direction used for dead-end U-turns
const int U_TURN_DIRECTION = RIGHT;

// After choosing to go straight at a junction, ignore junction
// patterns for this long so the same junction isn't detected twice
const unsigned long STRAIGHT_IGNORE_MS = 300;

// If a side edge touched a line this recently and everything then goes
// white, it was a corner we missed (NOT a dead end)
const unsigned long EDGE_MEMORY_MS = 400;

// Rotation (pivot in place) speeds. The left motor is weaker, so it gets more.
const int TURN_RIGHT_MOTOR_SPEED = 230;
const int TURN_LEFT_MOTOR_SPEED = 255;

// Full power at the start of every rotation to break the motors free
const unsigned long TURN_KICK_MS = 120;

// Drive forward after reading a turn so the wheels end up over the intersection.
// TUNE THIS: set TURN_PAUSE to 2000 temporarily and watch where the robot
// freezes. Wheels past the corner -> lower this. Before the corner -> raise it.
const unsigned long ADVANCE_BEFORE_TURN_MS = 150;

const unsigned long TURN_TIMEOUT = 3000;
const unsigned long UTURN_TIMEOUT = 5000;

const unsigned long TURN_PAUSE = 150;
const unsigned long CROSSROAD_CONFIRM_TIME = 100;
const unsigned long DEADEND_CONFIRM_TIME = 120;
const unsigned long TURN_CONFIRM_TIME = 100;   // corner pattern confirm time

// =============================================
// MAZE ROBOT STATES
// =============================================

bool hasFoundLine = false;

enum RobotState {
    WAITING_FOR_LINE,
    FOLLOWING_LINE,
    ADVANCING_BEFORE_TURN,
    PAUSING_BEFORE_TURN,
    TURNING
};

RobotState robotState = WAITING_FOR_LINE;

// =============================================
// MAZE TURN MEMORY (no longer used for turn patterns)
// =============================================

int pendingTurn = 0;
bool waitingForTurn = false;

// =============================================
// MAZE TIMERS
// =============================================

unsigned long stateStartTime = 0;
unsigned long whiteStartTime = 0;
unsigned long blackStartTime = 0;

bool whiteTimerRunning = false;
bool blackTimerRunning = false;

// Turn pattern confirm timer
unsigned long turnPatternStartTime = 0;
bool turnPatternTimerRunning = false;
int turnPatternDirection = 0;

// Junction patterns are ignored until this time (after going straight)
unsigned long ignoreJunctionsUntil = 0;

// Last side an edge sensor touched a line (0 = none)
int lastEdgeHint = 0;
unsigned long lastEdgeHintTime = 0;

// =============================================
// MAZE TURNING INFORMATION
// =============================================

int currentTurnDirection = RIGHT;

bool turnWaitForClear = false;
bool turnLineCleared = false;

// If true, the turn is cancelled after the advance when a line continues ahead
bool advanceSkipIfLineAhead = false;

unsigned long currentTurnTimeout = TURN_TIMEOUT;

// ============================================================================
// START MAZE MODE
// IMPORTANT: This function is placed AFTER the maze variables.
// ============================================================================

void startMazeMode()
{
    drive(0, 0);

    hasFoundLine = false;
    robotState = WAITING_FOR_LINE;

    pendingTurn = 0;
    waitingForTurn = false;

    whiteTimerRunning = false;
    blackTimerRunning = false;
    turnPatternTimerRunning = false;
    ignoreJunctionsUntil = 0;
    lastEdgeHint = 0;

    currentMode = MAZE_MODE;

    Serial.println();
    Serial.println("PARKING COMPLETE");
    Serial.println("Starting LINE MAZE...");
}

// ============================================================================
// SHARED MOTOR CONTROL
// ============================================================================

void setMotor(byte forwardPin, byte backwardPin, int speed)
{
    speed = constrain(speed, -255, 255);

    if (speed > 0)
    {
        analogWrite(forwardPin, speed);
        analogWrite(backwardPin, 0);
    }
    else if (speed < 0)
    {
        analogWrite(forwardPin, 0);
        analogWrite(backwardPin, -speed);
    }
    else
    {
        analogWrite(forwardPin, 0);
        analogWrite(backwardPin, 0);
    }
}

void stopMotors()
{
    setMotor(RIGHT_FORWARD, RIGHT_BACKWARD, 0);
    setMotor(LEFT_FORWARD, LEFT_BACKWARD, 0);
}

// Parking motor control
void drive(int right, int left)
{
    analogWrite(
        RIGHT_FORWARD_PIN,
        constrain(right, 0, 255)
    );

    analogWrite(
        RIGHT_REVERSE_PIN,
        constrain(-right, 0, 255)
    );

    analogWrite(
        LEFT_FORWARD_PIN,
        constrain(left, 0, 255)
    );

    analogWrite(
        LEFT_REVERSE_PIN,
        constrain(-left, 0, 255)
    );
}

// ============================================================================
// GRIPPER CONTROL
// ============================================================================

void setGripper(GripperState newState)
{
    currentGripperState = newState;
}

void initGripper()
{
    pinMode(GRIPPER_PIN, OUTPUT);
    digitalWrite(GRIPPER_PIN, LOW);
}

void updateGripper()
{
    const unsigned long now = micros();

    if (now - lastPulseTime < PWM_PERIOD_US)
        return;

    lastPulseTime = now;

    const unsigned int pulseWidth =
        (currentGripperState == OPEN)
        ? OPEN_PULSE_US
        : CLOSED_PULSE_US;

    digitalWrite(GRIPPER_PIN, HIGH);
    delayMicroseconds(pulseWidth);
    digitalWrite(GRIPPER_PIN, LOW);
}

void waitWithGripper(unsigned long durationMs)
{
    const unsigned long start = millis();

    while (millis() - start < durationMs)
    {
        updateGripper();
    }
}

// ============================================================================
// PARKING CODE
// ============================================================================

// =============================================
// PARKING LINE FOLLOWING
// =============================================

void parkingFollowLine()
{
    int balance = 0;

    for (int i = 0; i < SENSOR_COUNT; ++i)
    {
        const int reading = analogRead(lineSensors[i]);

        const bool onBlack = BLACK_READS_LOW
            ? reading < LINE_THRESHOLD
            : reading > LINE_THRESHOLD;

        if (onBlack)
        {
            balance += 2 * i - (SENSOR_COUNT - 1);
        }
    }

    if (!A7_IS_LEFT)
        balance = -balance;

    if (balance < 0)
    {
        drive(APPROACH_RIGHT_PWM, 0);
    }
    else if (balance > 0)
    {
        drive(0, APPROACH_LEFT_PWM);
    }
    else
    {
        drive(APPROACH_RIGHT_PWM, APPROACH_LEFT_PWM);
    }
}

// =============================================
// ULTRASONIC SENSOR
// =============================================

float readDistanceCm()
{
    const unsigned long previousPulse = lastPulseTime;

    while (lastPulseTime == previousPulse)
    {
        updateGripper();
    }

    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIG_PIN, LOW);

    const unsigned long duration =
        pulseIn(ECHO_PIN, HIGH, 12000);

    if (duration == 0)
        return -1.0f;

    return duration * 0.0343f / 2.0f;
}

// =============================================
// PARKING MAIN LOGIC
// =============================================

void parkingLoop()
{
    // Serial sensor readings
    if (millis() - ultimaLeituraMs >= 250)
    {
        ultimaLeituraMs = millis();

        for (int i = 0; i < SENSOR_COUNT; ++i)
        {
            if (i > 0)
                Serial.print('\t');

            Serial.print(analogRead(lineSensors[i]));
        }

        Serial.println();
    }

    // Parking finished: switch to maze mode.
    if (parkingPhase == DONE)
    {
        startMazeMode();
        return;
    }

    int blackCount = 0;
    bool centerBlack = false;

    for (int i = 0; i < SENSOR_COUNT; ++i)
    {
        int reading = analogRead(lineSensors[i]);

        bool onBlack = BLACK_READS_LOW
            ? reading < LINE_THRESHOLD
            : reading > LINE_THRESHOLD;

        if (onBlack)
        {
            ++blackCount;

            if (i == 3 || i == 4)
                centerBlack = true;
        }
    }

    const unsigned long now = millis();

    const bool wideBlack =
        blackCount >= SQUARE_MIN_SENSORS;

    // =================================
    // FIND EXIT LINE
    // =================================

    if (parkingPhase == FIND_EXIT_LINE)
    {
        if (centerBlack && blackCount <= 4)
        {
            parkingPhase = CARRY;
            parkingFollowLine();
        }
        else if (now - exitSearchStartMs >= EXIT_SEARCH_MS)
        {
            drive(0, 0);
            parkingPhase = DONE;
        }
        else
        {
            drive(
                APPROACH_RIGHT_PWM,
                APPROACH_LEFT_PWM
            );
        }

        return;
    }

    // =================================
    // WIDE BLACK SQUARE DETECTION
    // =================================

    if (wideBlack)
    {
        if (!timingSquare)
        {
            timingSquare = true;
            squareStartMs = now;
        }

        drive(
            APPROACH_RIGHT_PWM,
            APPROACH_LEFT_PWM
        );

        if (now - squareStartMs < SQUARE_CONFIRM_MS)
            return;

        timingSquare = false;

        // Carry phase: stop at the next square.
        if (parkingPhase == CARRY)
        {
            drive(0, 0);
            parkingPhase = DONE;
            return;
        }

        // =================================
        // PICKUP SEQUENCE
        // =================================

        waitWithGripper(PICKUP_EXTRA_MS);

        drive(0, 0);

        setGripper(CLOSED);

        waitWithGripper(GRIPPER_MOVE_MS);

        // Move forward after pickup.
        drive(
            APPROACH_RIGHT_PWM,
            APPROACH_LEFT_PWM
        );

        waitWithGripper(FORWARD_WT_MS);

        drive(0, 0);

        // =================================
        // LEFT TURN
        // =================================

        Serial.println("Starting left turn");

        drive(170, -190);

        waitWithGripper(TURN_LEFT_MS);

        drive(0, 0);

        Serial.println("Turn ended - staying stopped");

        // Parking sequence complete.
        parkingPhase = DONE;

        return;
    }

    timingSquare = false;

    // =================================
    // NORMAL PARKING MOVEMENT
    // =================================

    if (parkingPhase == APPROACH)
    {
        drive(
            APPROACH_RIGHT_PWM,
            APPROACH_LEFT_PWM
        );
    }
    else
    {
        parkingFollowLine();
    }
}

// ============================================================================
// LINE MAZE CODE
// ============================================================================

// =============================================
// MAZE SENSOR READING
// =============================================

void readSensors()
{
    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        sensorValues[i] = analogRead(lineSensors[i]);

        // 1 = black, 0 = white
        sensorStates[i] =
            sensorValues[i] > thresholds[i] ? 1 : 0;
    }
}

bool allWhite()
{
    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (sensorStates[i] == 1)
        {
            return false;
        }
    }

    return true;
}

bool allBlack()
{
    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (sensorStates[i] == 0)
        {
            return false;
        }
    }

    return true;
}

bool anyBlack()
{
    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (sensorStates[i] == 1)
        {
            return true;
        }
    }

    return false;
}

// Narrow center check: used to decide if the line continues straight
bool centerOnLine()
{
    return sensorStates[3] == 1 ||
           sensorStates[4] == 1;
}

// Wider zone used while rotating, so the new line is caught even if
// the pivot point is slightly off the center of the intersection
bool turnZoneOnLine()
{
    return sensorStates[2] == 1 ||
           sensorStates[3] == 1 ||
           sensorStates[4] == 1 ||
           sensorStates[5] == 1;
}

// =============================================
// TURN PATTERN DETECTION (tolerant)
// =============================================

// Right branch/corner: right half black, left edge white.
// Matches 00001111, 00011111, 00111111.
bool rightTurnDetected()
{
    return
        sensorStates[0] == 0 &&
        sensorStates[1] == 0 &&
        sensorStates[4] == 1 &&
        sensorStates[5] == 1 &&
        sensorStates[6] == 1 &&
        sensorStates[7] == 1;
}

// Left branch/corner: left half black, right edge white.
// Matches 11110000, 11111000, 11111100.
bool leftTurnDetected()
{
    return
        sensorStates[0] == 1 &&
        sensorStates[1] == 1 &&
        sensorStates[2] == 1 &&
        sensorStates[3] == 1 &&
        sensorStates[6] == 0 &&
        sensorStates[7] == 0;
}

// Remember which side an edge sensor last touched a line.
// Used to recognise a corner we missed (see the all-white case).
void updateEdgeHint()
{
    if (sensorStates[6] == 1 &&
        sensorStates[7] == 1 &&
        sensorStates[0] == 0)
    {
        lastEdgeHint = RIGHT;
        lastEdgeHintTime = millis();
    }
    else if (sensorStates[0] == 1 &&
             sensorStates[1] == 1 &&
             sensorStates[7] == 0)
    {
        lastEdgeHint = LEFT;
        lastEdgeHintTime = millis();
    }
}

// =============================================
// LINE POSITION
// =============================================

float calculatePosition()
{
    int total = 0;
    int activeSensors = 0;

    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (sensorStates[i] == 1)
        {
            total += sensorWeights[i];
            activeSensors++;
        }
    }

    if (activeSensors == 0)
    {
        return 999;
    }

    return (float)total / activeSensors;
}

// =============================================
// MAZE FOLLOW LINE
// =============================================

void followLine()
{
    linePosition = calculatePosition();

    if (linePosition == 999)
    {
        stopMotors();
        return;
    }

    error = linePosition - CENTER_OFFSET;
    correction = Kp * error;

    rightMotorSpeed =
        RIGHT_BASE_SPEED - correction;

    leftMotorSpeed =
        LEFT_BASE_SPEED + correction;

    rightMotorSpeed = constrain(
        rightMotorSpeed, MIN_SPEED, MAX_SPEED
    );

    leftMotorSpeed = constrain(
        leftMotorSpeed, MIN_SPEED, MAX_SPEED
    );

    setMotor(
        RIGHT_FORWARD,
        RIGHT_BACKWARD,
        rightMotorSpeed
    );

    setMotor(
        LEFT_FORWARD,
        LEFT_BACKWARD,
        leftMotorSpeed
    );
}

// =============================================
// START A TURN (rotation)
// =============================================

void startTurn(int direction, bool waitForClear, unsigned long timeout)
{
    currentTurnDirection = direction;
    currentTurnTimeout = timeout;

    turnWaitForClear = waitForClear;
    turnLineCleared = !waitForClear;

    // Timeout and kick are both counted from the start of the rotation
    stateStartTime = millis();

    robotState = TURNING;
}

// =============================================
// START A PAUSE BEFORE TURNING
// =============================================

void startPauseBeforeTurn(
    int direction,
    bool waitForClear,
    unsigned long timeout
)
{
    currentTurnDirection = direction;
    currentTurnTimeout = timeout;

    turnWaitForClear = waitForClear;
    turnLineCleared = !waitForClear;

    stateStartTime = millis();

    robotState = PAUSING_BEFORE_TURN;

    stopMotors();
}

// =============================================
// START DRIVING FORWARD BEFORE THE TURN
// skipIfLineAhead = true: if a line continues straight after the
// advance, cancel the turn and keep going straight instead.
// =============================================

void startAdvanceBeforeTurn(
    int direction,
    bool waitForClear,
    unsigned long timeout,
    bool skipIfLineAhead
)
{
    currentTurnDirection = direction;
    currentTurnTimeout = timeout;

    turnWaitForClear = waitForClear;
    turnLineCleared = !waitForClear;

    advanceSkipIfLineAhead = skipIfLineAhead;

    stateStartTime = millis();

    robotState = ADVANCING_BEFORE_TURN;
}

// =============================================
// ADVANCE STATE
// =============================================

void handleAdvance()
{
    // Drive straight so the wheels end up over the intersection
    setMotor(
        RIGHT_FORWARD,
        RIGHT_BACKWARD,
        RIGHT_BASE_SPEED
    );

    setMotor(
        LEFT_FORWARD,
        LEFT_BACKWARD,
        LEFT_BASE_SPEED
    );

    if (millis() - stateStartTime >= ADVANCE_BEFORE_TURN_MS)
    {
        // Non-preferred side: if the line continues straight, go straight
        if (advanceSkipIfLineAhead && centerOnLine())
        {
            Serial.println("Line ahead - going straight");

            ignoreJunctionsUntil = millis() + STRAIGHT_IGNORE_MS;

            whiteTimerRunning = false;
            blackTimerRunning = false;
            turnPatternTimerRunning = false;
            lastEdgeHint = 0;

            robotState = FOLLOWING_LINE;
            return;
        }

        startPauseBeforeTurn(
            currentTurnDirection,
            turnWaitForClear,
            currentTurnTimeout
        );
    }
}

// =============================================
// TURNING STATE
// =============================================

void handleTurning()
{
    // Safety timeout
    if (millis() - stateStartTime >= currentTurnTimeout)
    {
        stopMotors();

        Serial.println("Turn TIMEOUT");

        pendingTurn = 0;
        waitingForTurn = false;
        lastEdgeHint = 0;

        robotState = FOLLOWING_LINE;
        return;
    }

    // Check sensors (wider zone than the straight-ahead check)
    if (!turnLineCleared)
    {
        if (!turnZoneOnLine())
        {
            turnLineCleared = true;
        }
    }
    else
    {
        // Stop when the middle zone finds the new line
        if (turnZoneOnLine())
        {
            stopMotors();

            Serial.print("Turn took ms: ");
            Serial.println(millis() - stateStartTime);

            pendingTurn = 0;
            waitingForTurn = false;

            whiteTimerRunning = false;
            blackTimerRunning = false;
            turnPatternTimerRunning = false;
            lastEdgeHint = 0;

            robotState = FOLLOWING_LINE;
            return;
        }
    }

    // Full power at the start to break the motors free, then the turn speeds
    int rightPower = TURN_RIGHT_MOTOR_SPEED;
    int leftPower = TURN_LEFT_MOTOR_SPEED;

    if (millis() - stateStartTime < TURN_KICK_MS)
    {
        rightPower = 255;
        leftPower = 255;
    }

    // Rotate in place: wheels turn in opposite directions
    if (currentTurnDirection == RIGHT)
    {
        setMotor(
            RIGHT_FORWARD,
            RIGHT_BACKWARD,
            -rightPower
        );

        setMotor(
            LEFT_FORWARD,
            LEFT_BACKWARD,
            leftPower
        );
    }
    else
    {
        setMotor(
            RIGHT_FORWARD,
            RIGHT_BACKWARD,
            rightPower
        );

        setMotor(
            LEFT_FORWARD,
            LEFT_BACKWARD,
            -leftPower
        );
    }
}

// =============================================
// PAUSE STATE
// =============================================

void handlePause()
{
    stopMotors();

    if (millis() - stateStartTime >= TURN_PAUSE)
    {
        startTurn(
            currentTurnDirection,
            turnWaitForClear,
            currentTurnTimeout
        );
    }
}

// =============================================
// HANDLE CROSSROAD
// Right-hand wall rule: always take the preferred side.
// =============================================

void handleCrossroad()
{
    Serial.println("Crossroad");

    pendingTurn = 0;
    waitingForTurn = false;
    lastEdgeHint = 0;

    startAdvanceBeforeTurn(
        PREFERRED_TURN,
        true,
        TURN_TIMEOUT,
        false              // always turn at a crossroad
    );
}

// =============================================
// HANDLE DEAD END
// =============================================

void handleDeadEnd()
{
    Serial.println("Dead end");

    // U-turn (no advance, there is no line ahead)
    pendingTurn = 0;
    waitingForTurn = false;
    lastEdgeHint = 0;

    startPauseBeforeTurn(
        U_TURN_DIRECTION,
        false,
        UTURN_TIMEOUT
    );
}

// =============================================
// EXECUTE REMEMBERED TURN (no longer used)
// =============================================

void executeRememberedTurn()
{
    if (pendingTurn == LEFT || pendingTurn == RIGHT)
    {
        startPauseBeforeTurn(
            pendingTurn,
            false,
            TURN_TIMEOUT
        );
    }

    waitingForTurn = false;
}

// =============================================
// MAZE MAIN LOGIC
// =============================================

void mazeLoop()
{
    readSensors();

    // =================================
    // 1. STARTUP
    // =================================

    if (robotState == WAITING_FOR_LINE)
    {
        if (anyBlack())
        {
            hasFoundLine = true;
            robotState = FOLLOWING_LINE;
            stopMotors();
        }
        else
        {
            setMotor(
                RIGHT_FORWARD,
                RIGHT_BACKWARD,
                RIGHT_BASE_SPEED
            );

            setMotor(
                LEFT_FORWARD,
                LEFT_BACKWARD,
                LEFT_BASE_SPEED
            );

            return;
        }
    }

    // =================================
    // 2. HANDLE ADVANCE (before turn)
    // =================================

    if (robotState == ADVANCING_BEFORE_TURN)
    {
        handleAdvance();
        return;
    }

    // =================================
    // 3. HANDLE PAUSE
    // =================================

    if (robotState == PAUSING_BEFORE_TURN)
    {
        handlePause();
        return;
    }

    // =================================
    // 4. HANDLE TURNING
    // =================================

    if (robotState == TURNING)
    {
        handleTurning();
        return;
    }

    // =================================
    // 5. JUST WENT STRAIGHT THROUGH A JUNCTION:
    //    ignore junction patterns for a moment
    // =================================

    if (millis() < ignoreJunctionsUntil)
    {
        followLine();
        return;
    }

    // Remember which side an edge sensor touched a line
    updateEdgeHint();

    // =================================
    // 6. ALL BLACK = CROSSROAD (always preferred side)
    // =================================

    if (allBlack())
    {
        if (!blackTimerRunning)
        {
            blackStartTime = millis();
            blackTimerRunning = true;
        }

        if (millis() - blackStartTime >= CROSSROAD_CONFIRM_TIME)
        {
            handleCrossroad();
        }

        return;
    }
    else
    {
        blackTimerRunning = false;
    }

    // =================================
    // 7. CORNER / BRANCH PATTERN
    //    Right side black -> right, left side black -> left
    //    Preferred side: always turn.
    //    Other side: turn only if there is no line straight ahead.
    // =================================

    int detectedTurn = 0;

    if (rightTurnDetected())
        detectedTurn = RIGHT;
    else if (leftTurnDetected())
        detectedTurn = LEFT;

    if (detectedTurn != 0)
    {
        // Restart the timer if the pattern just appeared or changed side
        if (!turnPatternTimerRunning ||
            detectedTurn != turnPatternDirection)
        {
            turnPatternStartTime = millis();
            turnPatternDirection = detectedTurn;
            turnPatternTimerRunning = true;
        }

        // Pattern held long enough: advance a bit, then decide / rotate
        if (millis() - turnPatternStartTime >= TURN_CONFIRM_TIME)
        {
            turnPatternTimerRunning = false;
            lastEdgeHint = 0;

            Serial.println(
                detectedTurn == RIGHT
                ? "Corner pattern: RIGHT"
                : "Corner pattern: LEFT"
            );

            startAdvanceBeforeTurn(
                detectedTurn,
                true,                          // wait for the old line to clear
                TURN_TIMEOUT,
                detectedTurn != PREFERRED_TURN // other side: skip if line ahead
            );
            return;
        }

        followLine();
        return;
    }
<<<<<<< HEAD
    else
    {
        turnPatternTimerRunning = false;
=======
  }

  // No black detected
  if (activeSensors == 0) {
    return 999;
  }

  // All black: treat as a marker
  if (activeSensors == SENSOR_COUNT) {
    return CENTER_OFFSET;
  }

  return (float)total / activeSensors;
}

// =====================================
// FOLLOW LINE
// =====================================

void followLine() {
  error = linePosition - CENTER_OFFSET;

  // Detect a sharp turn
  if (error <= -2.0 || error >= 2.0) {
    sharpTurnUntil = millis() + SHARP_SENSITIVITY_TIME;
  }

  // Check whether sharp-turn mode is active
  bool sharpMode = (long)(sharpTurnUntil - millis()) > 0;

  // React faster during sharp turns
  float filterStrength = sharpMode
                           ? SHARP_FILTER_STRENGTH
                           : FILTER_STRENGTH;

  filteredError += filterStrength * (error - filteredError);

  // Stronger steering during sharp turns
  float steeringStrength = sharpMode
                             ? SHARP_KP
                             : Kp;

  correction = steeringStrength * filteredError;

  // Extra correction for right turns
  if (filteredError > 2.0) {
    correction *= 1.25;
  }

  // Remember the last direction
  if (filteredError < -0.5) {
    lastLineDirection = -1;
  } else if (filteredError > 0.5) {
    lastLineDirection = 1;
  }

  // Speed boost only on straight sections
  int boost = 0;

  if (filteredError > -1.0 && filteredError < 1.0 && !sharpMode) {
    boost = STRAIGHT_BOOST;
  }

  // Calculate motor speeds
  rightMotorSpeed =
    RIGHT_BASE_SPEED + boost - correction;

  leftMotorSpeed =
    LEFT_BASE_SPEED + boost + correction;

  // Allow tighter turns without reversing
  rightMotorSpeed = constrain(
    rightMotorSpeed, MIN_SPEED, MAX_SPEED);

  leftMotorSpeed = constrain(
    leftMotorSpeed, MIN_SPEED, MAX_SPEED);

  setMotor(
    RIGHT_FORWARD,
    RIGHT_BACKWARD,
    rightMotorSpeed);

  setMotor(
    LEFT_FORWARD,
    LEFT_BACKWARD,
    leftMotorSpeed);
}

// =====================================
// RECOVER LOST LINE
// =====================================

void recoverLine() {
  if (lostLineTime == 0) {
    lostLineTime = millis();
  }

  // Briefly continue previous movement
  if (millis() - lostLineTime < GAP_GRACE_TIME) {
    return;
  }

  // Sharper recovery in last known direction
  if (lastLineDirection < 0) {
    rightMotorSpeed = SEARCH_FAST;
    leftMotorSpeed = SEARCH_SLOW;
  } else if (lastLineDirection > 0) {
    rightMotorSpeed = SEARCH_SLOW;
    leftMotorSpeed = SEARCH_FAST;
  } else {
    rightMotorSpeed = RIGHT_BASE_SPEED;
    leftMotorSpeed = LEFT_BASE_SPEED;
  }

  setMotor(RIGHT_FORWARD, RIGHT_BACKWARD, rightMotorSpeed);
  setMotor(LEFT_FORWARD, LEFT_BACKWARD, leftMotorSpeed);
}

bool allSensorsBlack() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorStates[i] == 0) {
      return false;
    }
  }

  return true;
}

// =====================================
// SETUP
// =====================================

void setup() {
  Serial.begin(9600);

  pinMode(RIGHT_FORWARD, OUTPUT);
  pinMode(RIGHT_BACKWARD, OUTPUT);
  pinMode(LEFT_FORWARD, OUTPUT);
  pinMode(LEFT_BACKWARD, OUTPUT);

  // Ultrasonic sensor pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  // Allow the first line-sensor reading immediately.
  lastSensorReadTime = millis() - SENSOR_INTERVAL;

  stopMotors();
  initGripper();
  setGripper(OPEN);
  waitWithGripper(GRIPPER_MOVE_MS);
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {
  // If the robot has finished reversing, remain stopped
  if (reverseFinished) {
    stopMotors();
    return;
  }

  // If the all-black stop condition was triggered
  if (stoppedOnAllBlack) {
    // Wait briefly before reversing
    if (!reverseStarted) {
      if (millis() - stopTime >= REVERSE_DELAY) {
        // Reverse both motors
        setMotor(
          RIGHT_FORWARD,
          RIGHT_BACKWARD,
          -RIGHT_BASE_SPEED);

        setMotor(
          LEFT_FORWARD,
          LEFT_BACKWARD,
          -LEFT_BASE_SPEED);

        reverseStarted = true;
        stopTime = millis();
      }

      return;
>>>>>>> f795cec3b7b532a158544ce4c679673b29333345
    }

    // =================================
    // 8. ALL WHITE = MISSED CORNER OR DEAD END
    // =================================

    if (allWhite())
    {
        // A side edge touched a line a moment ago and now everything is
        // white: that was a corner we missed, not a dead end. Turn that way.
        if (lastEdgeHint != 0 &&
            millis() - lastEdgeHintTime <= EDGE_MEMORY_MS)
        {
            Serial.println(
                lastEdgeHint == RIGHT
                ? "Missed corner recovered: RIGHT"
                : "Missed corner recovered: LEFT"
            );

            const int hintedTurn = lastEdgeHint;
            lastEdgeHint = 0;

            whiteTimerRunning = false;

            startAdvanceBeforeTurn(
                hintedTurn,
                false,         // sensors are already on white
                TURN_TIMEOUT,
                false
            );
            return;
        }

        if (!whiteTimerRunning)
        {
            whiteStartTime = millis();
            whiteTimerRunning = true;
        }

        if (millis() - whiteStartTime >= DEADEND_CONFIRM_TIME)
        {
            handleDeadEnd();
        }

        return;
    }
    else
    {
        whiteTimerRunning = false;
    }

    // =================================
    // 9. FOLLOW LINE
    // =================================

    followLine();
<<<<<<< HEAD
}

// ============================================================================
// SETUP
// ============================================================================

void setup()
{
    Serial.begin(115200);

    Serial.println("A7\tA6\tA5\tA4\tA3\tA2\tA1\tA0");

    pinMode(RIGHT_FORWARD_PIN, OUTPUT);
    pinMode(RIGHT_REVERSE_PIN, OUTPUT);
    pinMode(LEFT_FORWARD_PIN, OUTPUT);
    pinMode(LEFT_REVERSE_PIN, OUTPUT);

    drive(0, 0);

    initGripper();
    setGripper(OPEN);
    waitWithGripper(GRIPPER_MOVE_MS);

    randomSeed(analogRead(A0) ^ micros());

    Serial.println("Parking mode started.");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop()
{
    // Keep the gripper receiving servo pulses
    // during both parking and maze operation.
    updateGripper();

    if (currentMode == PARKING_MODE)
    {
        parkingLoop();
    }
    else if (currentMode == MAZE_MODE)
    {
        mazeLoop();
    }
=======
  }

  enum Phase { APPROACH, FIND_EXIT_LINE, CARRY, DONE };
  static Phase phase = APPROACH;

 
  constexpr int SQUARE_MIN_SENSORS = 6;
  constexpr unsigned long SQUARE_CONFIRM_MS = 200;
  constexpr unsigned long PICKUP_EXTRA_MS = 0;
  constexpr unsigned long EXIT_SEARCH_MS = 1500;

  static bool timingSquare = false;
  static unsigned long squareStartMs = 0;
  static unsigned long exitSearchStartMs = 0;

  updateGripper();

static unsigned long ultimaLeituraMs = 0;

if (millis() - ultimaLeituraMs >= 250) {
  ultimaLeituraMs = millis();

  for (int i = 0; i < SENSOR_COUNT; ++i) {
    if (i > 0) Serial.print('\t');
    Serial.print(analogRead(lineSensors[i]));
  }
  Serial.println();
}

  if (phase == DONE) return;

  int blackCount = 0;
  bool centerBlack = false;

  for (int i = 0; i < SENSOR_COUNT; ++i) {
    int reading = analogRead(lineSensors[i]);
    bool onBlack = BLACK_READS_LOW
        ? reading < LINE_THRESHOLD
        : reading > LINE_THRESHOLD;

    if (onBlack) {
      ++blackCount;
      if (i == 3 || i == 4) centerBlack = true;
    }
  }

  const unsigned long now = millis();
  const bool wideBlack = blackCount >= SQUARE_MIN_SENSORS;

  
  if (phase == FIND_EXIT_LINE) {
    if (centerBlack && blackCount <= 4) {
      phase = CARRY;
      followLine();
    return;
  }

  if (wideBlack) {
    if (!timingSquare) {
      timingSquare = true;
      squareStartMs = now;
    }

    waitWithGripper(PICKUP_EXTRA_MS);
    setGripper(CLOSED);
    waitWithGripper(GRIPPER_MOVE_MS);
waitWithGripper(FORWARD_WT_MS);                                   

Serial.println("Starting left turn");
waitWithGripper(TURN_LEFT_MS);

Serial.println("Turn ended - staying stopped");
phase = DONE;
return;
  }

  timingSquare = false;

  if (phase == APPROACH) {
  }
>>>>>>> f795cec3b7b532a158544ce4c679673b29333345
}