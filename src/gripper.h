#ifndef GRIPPER_H
#define GRIPPER_H
#include <Arduino.h>

// two states
enum GripperState {
  OPEN,
  CLOSED
};

// config
#define GRIPPER_PIN 4
#define OPEN_PULSE_US 2000
#define CLOSED_PULSE_US 900
#define PWM_PERIOD_US 20000

// internal state tracking
static GripperState currentGripperState = OPEN;
static unsigned long lastPulseTime = 0;

// setup() to set up
void initGripper() {
  pinMode(GRIPPER_PIN, OUTPUT);
  digitalWrite(GRIPPER_PIN, LOW);
}

// call to change the state
void setGripper(GripperState newState) {
  currentGripperState = newState;
}

// call continuously inside loop() to hold the servo in its current state (doesnt loosen up)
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
#endif