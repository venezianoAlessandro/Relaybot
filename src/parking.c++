#include <Arduino.h>

// Motor driver inputs
constexpr int R_FWD = 3;
constexpr int R_REV = 5;
constexpr int L_FWD = 6;
constexpr int L_REV = 9;


constexpr int IR_COUNT = 8;
constexpr int irPins[IR_COUNT] = {A7, A6, A5, A4, A3, A2, A1, A0};
constexpr int IR_CUT = 800;
constexpr bool BLACK_LOW = false;
constexpr bool A7_LEFT = false;


constexpr int TRIG = 12;
constexpr int ECHO = 13;
constexpr float GRIP_CM = 7.0f;
constexpr int EXIT_R = 180;
constexpr int EXIT_L = 205;
constexpr unsigned long EXIT_MS = 3000;

// Drive and turn settings
constexpr int R_PWM = 180;
constexpr int L_PWM = 205;
constexpr unsigned long POST_GRIP_MS = 900;
constexpr unsigned long SEEK_LIMIT_MS = 5000;
constexpr unsigned long TURN_MS = 860;

enum GripperState { OPEN, CLOSED };

constexpr int GRIP_PIN = 4;
constexpr unsigned int OPEN_US = 1900;
constexpr unsigned int CLOSE_US = 900;
constexpr unsigned long FRAME_US = 20000;
constexpr unsigned long GRIP_MS = 700;

GripperState grip = OPEN;
unsigned long lastPulseUs = 0;


unsigned long seekMs = 0;
unsigned long pingMs = 0;
bool sampled = false;
bool canGo = false;
bool isDone = false;
int nearHits = 0;

void setGripper(GripperState target);

void initGripper() {
  pinMode(GRIP_PIN, OUTPUT);
  digitalWrite(GRIP_PIN, LOW);
}

void setGripper(GripperState target) {
  grip = target;
}

void updateGripper() {
  const unsigned long now = micros();
  if (now - lastPulseUs < FRAME_US) return;

  lastPulseUs = now;
  const unsigned int widthUs = (grip == OPEN) ? OPEN_US : CLOSE_US;

  digitalWrite(GRIP_PIN, HIGH);
  delayMicroseconds(widthUs);
  digitalWrite(GRIP_PIN, LOW);
}

void waitWithGripper(unsigned long waitMs) {
  const unsigned long start = millis();
  while (millis() - start < waitMs) {
    updateGripper();
  }
}

void drive(int rCmd, int lCmd) {
  analogWrite(R_FWD, constrain(rCmd, 0, 255));
  analogWrite(R_REV, constrain(-rCmd, 0, 255));
  analogWrite(L_FWD, constrain(lCmd, 0, 255));
  analogWrite(L_REV, constrain(-lCmd, 0, 255));
}

void followLine() {
  int steer = 0;

  for (int i = 0; i < IR_COUNT; ++i) {
    const int raw = analogRead(irPins[i]);
    const bool black = BLACK_LOW
        ? raw < IR_CUT
        : raw > IR_CUT;

    if (black) {
      steer += 2 * i - (IR_COUNT - 1);
    }
  }

  if (!A7_LEFT) steer = -steer;

  if (steer < 0) {
    drive(R_PWM, 0);
  } else if (steer > 0) {
    drive(0, L_PWM);
  } else {
    drive(R_PWM, L_PWM);
  }
}


float readDistanceCm() {
  const unsigned long prevUs = lastPulseUs;
  while (lastPulseUs == prevUs) {
    updateGripper();
  }

  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  const unsigned long echoUs = pulseIn(ECHO, HIGH, 12000);
  if (echoUs == 0) return -1.0f;

  return echoUs * 0.0343f / 2.0f;
}

void setup() {
  Serial.begin(115200);
  Serial.println("A7\tA6\tA5\tA4\tA3\tA2\tA1\tA0");
  pinMode(R_FWD, OUTPUT);
  pinMode(R_REV, OUTPUT);
  pinMode(L_FWD, OUTPUT);
  pinMode(L_REV, OUTPUT);

  drive(0, 0);
  initGripper();
  setGripper(OPEN);
  waitWithGripper(GRIP_MS);
}

void loop() {
  enum Phase { SEEK, FIND_LINE, CARRY, DONE };
  static Phase phase = SEEK;

  constexpr int MIN_BLACK = 6;
  constexpr unsigned long SQUARE_MS = 200;
  constexpr unsigned long PRE_GRIP_MS = 0;
  constexpr unsigned long SEARCH_MS = 1500;

  static bool timing = false;
  static unsigned long wideMs = 0;
  static unsigned long findMs = 0;

  updateGripper();

  static unsigned long printMs = 0;
    if (millis() - printMs >= 250) {
    printMs = millis();

    for (int i = 0; i < IR_COUNT; ++i) {
      if (i > 0) Serial.print('\t');
      Serial.print(analogRead(irPins[i]));
    }
    Serial.println();
  }

  if (phase == DONE) return;

  int nBlack = 0;
  bool center = false;

  for (int i = 0; i < IR_COUNT; ++i) {
    int raw = analogRead(irPins[i]);
    bool black = BLACK_LOW
        ? raw < IR_CUT
        : raw > IR_CUT;

    if (black) {
      ++nBlack;
      if (i == 3 || i == 4) center = true;
    }
  }

  const unsigned long now = millis();
  const bool wide = nBlack >= MIN_BLACK;


  if (phase == FIND_LINE) {
    if (center && nBlack <= 4) {
      phase = CARRY;
      followLine();
    } else if (now - findMs >= SEARCH_MS) {
      drive(0, 0);
      phase = DONE;
    } else {
      drive(R_PWM, L_PWM);
    }
    return;
  }

  if (wide) {
    if (!timing) {
      timing = true;
      wideMs = now;
    }

    drive(R_PWM, L_PWM);
    if (now - wideMs < SQUARE_MS) return;

    timing = false;

    if (phase == CARRY) {
      drive(0, 0);
      phase = DONE;
      return;
    }


    waitWithGripper(PRE_GRIP_MS);
    drive(0, 0);
    setGripper(CLOSED);
    waitWithGripper(GRIP_MS);

    drive(R_PWM, L_PWM);
    waitWithGripper(POST_GRIP_MS);
    drive(0, 0);

    drive(170, -190);
    waitWithGripper(TURN_MS);
    drive(0, 0);

    phase = DONE;
    return;
  }

  timing = false;

  if (phase == SEEK) {
    drive(R_PWM, L_PWM);
  } else {
    followLine();
  }
}
