#include "gripper.h"

// config
constexpr uint8_t GRIPPER_PIN = 4;
constexpr unsigned int OPEN_PULSE_US = 2000;
constexpr unsigned int CLOSED_PULSE_US = 900;
constexpr unsigned long PWM_PERIOD_US = 20000;

// state tracking internal
static GripperState currentGripperState = OPEN;
static unsigned long lastPulseTime = 0;

void initGripper() {
  pinMode(GRIPPER_PIN, OUTPUT);
  digitalWrite(GRIPPER_PIN, LOW);
}

// sets the state
void setGripper(GripperState newState) {
  currentGripperState = newState;
}

// keeps the state in place
void updateGripper() {
  unsigned long now = micros();

  if (now - lastPulseTime >= PWM_PERIOD_US) {
    lastPulseTime = now;

    unsigned int pulseWidth = (currentGripperState == OPEN) ? OPEN_PULSE_US : CLOSED_PULSE_US;

    digitalWrite(GRIPPER_PIN, HIGH);
    delayMicroseconds(pulseWidth);
    digitalWrite(GRIPPER_PIN, LOW);
  }
}