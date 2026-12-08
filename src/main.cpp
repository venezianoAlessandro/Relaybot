#include <Arduino.h>
//A1 = LEFT MOTOR
//A2 = RIGHT MOTOR
const int MOTOR_A_R = 3; // Pin for Motor A
const int MOTOR_A_L = 5; // Pin for Motor A
const int MOTOR_B_R = 9; // Pin for Motor B
const int MOTOR_B_L = 8; // Pin for Motor B
void setup() {
  // Initialize serial communication at 9600 bits per second:
  Serial.begin(9600);
  pinMode(MOTOR_A_R,OUTPUT); // right motor
  pinMode(MOTOR_A_L,OUTPUT); // left motor 
  pinMode(MOTOR_B_R,OUTPUT); // right motor
  pinMode(MOTOR_B_L,OUTPUT); // left motor 
}

void loop() {
  // Your main code here
  //speed forward motion
  for(int pwn = 0; pwn < 256; pwn++) {
    analogWrite(MOTOR_A_R, 0); // Set pin 10 to HIGH (full speed)
    analogWrite(MOTOR_A_L, pwn); // Set pin 11 to HIGH (full speed)
    delay(100); // Wait for 100 milliseconds
  }
  analogWrite(MOTOR_A_R, 64); // Set pin 10 to HIGH (full speed)
  analogWrite(MOTOR_B_L, 64); // Set pin 11 to HIGH (full speed)

  //stop
  analogWrite(MOTOR_A_R, 0); // Set pin 10 to LOW (stop)
  analogWrite(MOTOR_A_L, 0); // Set pin 11 to LOW (stop)
//wait 10 seconds
  delay(1000); // Wait for 1 seconds
}

void motorBackward(int speed) {
  analogWrite(MOTOR_A_R , speed); // Set pin 10 to HIGH (full speed)
  analogWrite(MOTOR_A_L, speed); // Set pin 11 to LOW (stop)
}
void motorForward(int speed) {
  analogWrite(MOTOR_B_R, speed); // Set pin 10 to LOW (stop)
  analogWrite(MOTOR_B_L, speed); // Set pin 11 to HIGH (full speed)
}
void motorStop() {
  analogWrite(MOTOR_A_R, 0); // Set pin 10 to LOW (stop)
  analogWrite(MOTOR_A_L, 0); // Set pin 11 to LOW (stop)
}
