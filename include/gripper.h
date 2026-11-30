#ifndef GRIPPER_H
#define GRIPPER_H
#include <Arduino.h>

enum GripperState {
  OPEN,
  CLOSED
};

void initGripper();
void setGripper(GripperState newState);
void updateGripper();

#endif