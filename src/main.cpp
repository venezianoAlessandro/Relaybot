#include <Arduino.h>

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

const int SENSOR_COUNT = 8;

// Read the line sensors every 250 milliseconds
const unsigned long SENSOR_INTERVAL = 250;
unsigned long lastSensorReadTime = 0;

int lineSensors[SENSOR_COUNT] = {
  A7, A6, A5, A4, A3, A2, A1, A0
};

// Sensor weights: left to right
int sensorWeights[SENSOR_COUNT] = {  // feedback: check for strange behavior and increase the values
  -7, -5, -3, -1, 1, 3, 5, 7
};

// Individual sensor thresholds
int thresholds[SENSOR_COUNT] = {
  645,  // A7
  694,  // A6
  654,  // A5
  632,  // A4
  587,  // A3
  606,  // A2
  535,  // A1
  510   // A0
};

int sensorValues[SENSOR_COUNT];
int sensorStates[SENSOR_COUNT];

// =====================================
// ULTRASONIC SENSOR (HC-SR04)
// =====================================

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

const float CENTER_OFFSET = 2.0;

// Normal steering
const float Kp = 20.0;

// Sharp-turn steering
const float SHARP_KP = 65.0;

// Sensor filtering
const float FILTER_STRENGTH = 0.25;
const float SHARP_FILTER_STRENGTH = 0.85;

// Sharp-turn detection duration
const unsigned long SHARP_SENSITIVITY_TIME = 700;
unsigned long sharpTurnUntil = 0;

// Line position and calculations
float linePosition = 0;
float filteredError = 0;

float error = 0;
float correction = 0;

// Motor speeds
int rightMotorSpeed = 0;
int leftMotorSpeed = 0;

const int MAX_SPEED = 255;
const int MIN_SPEED = 90;

const int STRAIGHT_BOOST = 15;

// Remember last direction
int lastLineDirection = 0;

// Recovery settings
const unsigned long GAP_GRACE_TIME = 200;
unsigned long lostLineTime = 0;

// Sharper recovery turn
const int SEARCH_FAST = 240;
const int SEARCH_SLOW = 70;

// =====================================
// ALL-BLACK STOP DETECTION
// =====================================

const unsigned long ALL_BLACK_STOP_TIME = 200;

unsigned long allBlackStartTime = 0;

bool allBlackTimerRunning = false;
bool stoppedOnAllBlack = false;

// =====================================
// REVERSE AFTER STOP
// =====================================

const unsigned long REVERSE_DELAY = 200;
const unsigned long REVERSE_TIME = 1000;

unsigned long stopTime = 0;

bool reverseStarted = false;
bool reverseFinished = false;

// =====================================
// MOTOR CONTROL
// =====================================

void setMotor(byte forwardPin, byte backwardPin, int speed) {
  speed = constrain(speed, -MAX_SPEED, MAX_SPEED);

  if (speed > 0) {
    analogWrite(forwardPin, speed);
    analogWrite(backwardPin, 0);
  } else if (speed < 0) {
    analogWrite(forwardPin, 0);
    analogWrite(backwardPin, -speed);
  } else {
    analogWrite(forwardPin, 0);
    analogWrite(backwardPin, 0);
  }
}

void stopMotors() {
  setMotor(RIGHT_FORWARD, RIGHT_BACKWARD, 0);
  setMotor(LEFT_FORWARD, LEFT_BACKWARD, 0);
}

// =====================================
// READ ULTRASONIC SENSOR
// =====================================

int readDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);

  // No echo received
  if (duration == 0) {
    return 999;
  }

  int distance = duration * 0.0343 / 2;

  return distance;
}

// =====================================
// OBSTACLE AVOIDANCE
// =====================================

void avoidObstacle() {
  unsigned long currentTime = millis();

  int rightNormal = RIGHT_BASE_SPEED * AVOID_SPEED_SCALE;
  int leftNormal = LEFT_BASE_SPEED * AVOID_SPEED_SCALE;

  switch (avoidState) {
    // 1. Stop before going around the object
    case AVOID_STOP:

      stopMotors();

      if (currentTime - avoidStartTime >= AVOID_STOP_TIME) {
        avoidState = AVOID_CURVE_LEFT;
        avoidStartTime = currentTime;
      }

      break;

    // 2. Curve left around the object
    case AVOID_CURVE_LEFT:

      setMotor(
        RIGHT_FORWARD,
        RIGHT_BACKWARD,
        rightNormal);

      setMotor(
        LEFT_FORWARD,
        LEFT_BACKWARD,
        leftNormal / 2);

      if (currentTime - avoidStartTime >= AVOID_CURVE_LEFT_TIME) {
        avoidState = AVOID_FORWARD;
        avoidStartTime = currentTime;
      }

      break;

    // 3. Drive straight past the object using calibrated speeds
    case AVOID_FORWARD:

      setMotor(
        RIGHT_FORWARD,
        RIGHT_BACKWARD,
        rightNormal);

      setMotor(
        LEFT_FORWARD,
        LEFT_BACKWARD,
        leftNormal);

      if (currentTime - avoidStartTime >= AVOID_FORWARD_TIME) {
        avoidState = AVOID_CURVE_RIGHT;
        avoidStartTime = currentTime;
      }

      break;

    // 4. Curve right back towards the original line
    case AVOID_CURVE_RIGHT:

      setMotor(
        RIGHT_FORWARD,
        RIGHT_BACKWARD,
        rightNormal / 2);

      setMotor(
        LEFT_FORWARD,
        LEFT_BACKWARD,
        leftNormal);

      if (currentTime - avoidStartTime >= AVOID_CURVE_RIGHT_TIME) {
        avoidState = AVOID_FIND_LINE;
        avoidStartTime = currentTime;
      }

      break;

    // 5. Angle gently right/forward until the black line is hit
    case AVOID_FIND_LINE:

      // Only update the sensors every 250 ms.
      if (!readSensors()) {
        // Keep searching for the line between sensor readings.
        setMotor(
          RIGHT_FORWARD,
          RIGHT_BACKWARD,
          rightNormal * 0.75);

        setMotor(
          LEFT_FORWARD,
          LEFT_BACKWARD,
          leftNormal);

        break;
      }

      linePosition = calculatePosition();

      // Black line found!
      if (linePosition != 999 && !allSensorsBlack()) {
        avoidState = NOT_AVOIDING;

        lostLineTime = 0;
        lastLineDirection = -1;  // Bias left turn onto the line

        followLine();
      } else {
        // Drive forward with a slight right bias to re-intersect the line
        setMotor(
          RIGHT_FORWARD,
          RIGHT_BACKWARD,
          rightNormal * 0.75);

        setMotor(
          LEFT_FORWARD,
          LEFT_BACKWARD,
          leftNormal);
      }

      break;

    default:
      break;
  }
}

// =====================================
// READ SENSORS
// =====================================

bool readSensors() {
  unsigned long currentTime = millis();

  // Wait until 250 ms have passed since the previous sensor reading.
  if (currentTime - lastSensorReadTime < SENSOR_INTERVAL) {
    return false;
  }

  lastSensorReadTime = currentTime;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorValues[i] = analogRead(lineSensors[i]);

    sensorStates[i] =
      sensorValues[i] > thresholds[i] ? 1 : 0;
  }

  return true;
}

// =====================================
// CALCULATE LINE POSITION
// =====================================

float calculatePosition() {
  int total = 0;
  int activeSensors = 0;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorStates[i] == 1) {
      total += sensorWeights[i];
      activeSensors++;
    }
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
    }

    // Reverse for one second
    if (millis() - stopTime >= REVERSE_TIME) {
      stopMotors();
      reverseFinished = true;
    }

    return;
  }

  // =====================================
  // OBSTACLE AVOIDANCE CHECK
  // =====================================

  // Continue the avoidance manoeuvre if active
  if (avoidState != NOT_AVOIDING) {
    avoidObstacle();
    return;
  }

  // Read ultrasonic distance
  int distance = readDistance();

  // Object detected within 10 cm
  if (distance > 0 && distance <= OBSTACLE_DISTANCE) {
    stopMotors();

    avoidState = AVOID_STOP;
    avoidStartTime = millis();

    return;
  }

  // Continue only when a fresh sensor reading is available.
  if (!readSensors()) {
    return;
  }

  // Check whether all sensors detect black
  if (allSensorsBlack()) {
    if (!allBlackTimerRunning) {
      allBlackStartTime = millis();
      allBlackTimerRunning = true;
    }

    if (millis() - allBlackStartTime >= ALL_BLACK_STOP_TIME) {
      stopMotors();

      stoppedOnAllBlack = true;
      stopTime = millis();

      return;
    }
  } else {
    allBlackTimerRunning = false;
  }

  linePosition = calculatePosition();

  if (linePosition == 999) {
    recoverLine();
  } else {
    lostLineTime = 0;
    followLine();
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
}