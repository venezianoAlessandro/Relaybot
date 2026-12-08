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


void drive(int right, int left) {
  analogWrite(RIGHT_FORWARD_PIN, constrain(right, 0, 255));
  analogWrite(RIGHT_REVERSE_PIN, constrain(-right, 0, 255));
  analogWrite(LEFT_FORWARD_PIN, constrain(left, 0, 255));
  analogWrite(LEFT_REVERSE_PIN, constrain(-left, 0, 255));
}

void followLine() {
  int balance = 0;

  for (int i = 0; i < SENSOR_COUNT; ++i) {
    const int reading = analogRead(lineSensors[i]);
    const bool onBlack = BLACK_READS_LOW
        ? reading < LINE_THRESHOLD
        : reading > LINE_THRESHOLD;

    if (onBlack) {
      balance += 2 * i - (SENSOR_COUNT - 1);
    }
  }

  if (!A7_IS_LEFT) balance = -balance;

  if (balance < 0) {
    drive(APPROACH_RIGHT_PWM, 0);
  } else if (balance > 0) {
    drive(0, APPROACH_LEFT_PWM);
  } else {
    drive(APPROACH_RIGHT_PWM, APPROACH_LEFT_PWM);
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


  void setup() {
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
}

void loop() {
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
    } else if (now - exitSearchStartMs >= EXIT_SEARCH_MS) {
      drive(0, 0);
      phase = DONE;
    } else {
      drive(APPROACH_RIGHT_PWM, APPROACH_LEFT_PWM);
    }
    return;
  }

  if (wideBlack) {
    if (!timingSquare) {
      timingSquare = true;
      squareStartMs = now;
    }

    drive(APPROACH_RIGHT_PWM, APPROACH_LEFT_PWM);
    if (now - squareStartMs < SQUARE_CONFIRM_MS) return;

    timingSquare = false;

    if (phase == CARRY) {
      drive(0, 0);  
      phase = DONE;
      return;
    }

    waitWithGripper(PICKUP_EXTRA_MS);
    drive(0, 0);
    setGripper(CLOSED);
    waitWithGripper(GRIPPER_MOVE_MS);

    drive(APPROACH_RIGHT_PWM, APPROACH_LEFT_PWM);
waitWithGripper(FORWARD_WT_MS);
drive(0, 0);                                   

Serial.println("Starting left turn");
drive(170, -190);
waitWithGripper(TURN_LEFT_MS);
drive(0, 0);

Serial.println("Turn ended - staying stopped");
phase = DONE;
return;
  }

  timingSquare = false;

  if (phase == APPROACH) {

    drive(APPROACH_RIGHT_PWM, APPROACH_LEFT_PWM);
  } else {
    followLine();
  }
}