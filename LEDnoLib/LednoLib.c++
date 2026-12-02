#include <Arduino.h>
#define LED_PIN 7
#define LED_COUNT 4

//temporarily every LED func will use delay(), in the main compile we will use millis()
//this is just to make sure LEDs are working, and we have a LED sequence for each state ready

// Stores the RGB values of each LED
uint8_t colors[LED_COUNT][3] = {0};


// Sends data directly to the NeoPixels
// aka. makes a (PORTD) register for the LED pin, and sends data to it, this is done to make the LED sequence faster
//also '~' inverts the bits, so 0 becomes 1 and 1 becomes 0.
void sendByte(uint8_t data) {
  uint8_t high = PORTD | (1 << LED_PIN);
  uint8_t low = PORTD & ~(1 << LED_PIN);
  uint8_t bits = 8;

  asm volatile(
    "1:                 \n\t"
    "out %[port], %[hi] \n\t"

    "nop \n\t"
    "nop \n\t"
    "nop \n\t"
    "nop \n\t"

    "sbrs %[data], 7    \n\t"
    "out %[port], %[lo] \n\t"

    "nop \n\t"
    "nop \n\t"
    "nop \n\t"
    "nop \n\t"
    "nop \n\t"

    "out %[port], %[lo] \n\t"
    "lsl %[data]        \n\t"
    "dec %[bits]        \n\t"

    "nop \n\t"
    "nop \n\t"
    "nop \n\t"

    "brne 1b           \n\t"

    : [data] "+&r" (data),
      [bits] "+&r" (bits)
    : [port] "I" (_SFR_IO_ADDR(PORTD)),
      [hi] "r" (high),
      [lo] "r" (low)
  );
}


// Changes the colour of an individual LED
void setPixelColor(int led, uint8_t red, uint8_t green, uint8_t blue) {

  if (led < 0 || led >= LED_COUNT) return;

  colors[led][0] = red;
  colors[led][1] = green;
  colors[led][2] = blue;
}


// Sends the stored colours to all four LEDs, without interrupts to ensure the timing is correct
void showLEDs() {
  noInterrupts();

  for (int i = 0; i < LED_COUNT; i++) {
    sendByte(colors[i][0]); // Green
    sendByte(colors[i][1]); // Red
    sendByte(colors[i][2]); // Blue
  }

  interrupts();

  delayMicroseconds(300);
}


// Changes all four LEDs to the same colour
void setColor(uint8_t red, uint8_t green, uint8_t blue) {

  for (int i = 0; i < LED_COUNT; i++) {
    setPixelColor(i, red, green, blue);
  }

  showLEDs();
}


// Turns all LEDs off
void clearLED() {
  setColor(0, 0, 0);
}

  // R -> G -> B, max. of 50 for the sake of our eyes + battery life. 255 IS possible max tho.
  //backleft = 0
  //backright = 1
  //frontright = 2
  //frontleft = 3

void forwardLED(){
  clearLED();
  setPixelColor(0, 50, 0, 0);
  setPixelColor(1, 50, 0, 0);
  setPixelColor(2, 50, 50, 50);
  setPixelColor(3, 50, 50, 50);
  showLEDs();

  delay(2000);
}

void turnRightLED(){
  clearLED();
  setPixelColor(0, 50, 0, 0);
  setPixelColor(1, 50, 50, 0);
  setPixelColor(2, 50, 50, 0);
  setPixelColor(3, 50, 50, 50);
  showLEDs();

  delay(500);

  setPixelColor(0, 50, 0, 0);
  setPixelColor(1, 0, 0, 0);
  setPixelColor(2, 0, 0, 0);
  setPixelColor(3, 50, 50, 50);
  showLEDs();

  delay(500);

  setPixelColor(0, 50, 0, 0);
  setPixelColor(1, 50, 50, 0);
  setPixelColor(2, 50, 50, 0);
  setPixelColor(3, 50, 50, 50);
  showLEDs();

  delay(500);
}

void turnLeftLED(){
  clearLED();
  setPixelColor(0, 50, 50, 0);
  setPixelColor(1, 50, 0, 0);
  setPixelColor(2, 50, 50, 50);
  setPixelColor(3, 50, 50, 0);
  showLEDs();

  delay(500);

  setPixelColor(0, 0, 0, 0);
  setPixelColor(1, 50, 0, 0);
  setPixelColor(2, 50, 50, 50);
  setPixelColor(3, 0, 0, 0);
  showLEDs();

  delay(500);

  setPixelColor(0, 50, 50, 0);
  setPixelColor(1, 50, 0, 0);
  setPixelColor(2, 50, 50, 50);
  setPixelColor(3, 50, 50, 0);
  showLEDs();
  
  delay(500);
}

void avoidObjectLED(){
  clearLED();

  setPixelColor(0, 50, 50, 0);
  setPixelColor(1, 50, 50, 0);
  setPixelColor(2, 50, 0, 0);
  setPixelColor(3, 50, 0, 0);
  showLEDs();

}

void parkingLED(){
  clearLED();

  setPixelColor(0, 50, 0, 0);
  setPixelColor(1, 50, 0, 0);
  setPixelColor(2, 50, 50, 0);
  setPixelColor(3, 50, 50, 0);
  showLEDs();

  delay(500);

  setPixelColor(0, 0, 0, 0);
  setPixelColor(1, 0, 0, 0);
  setPixelColor(2, 50, 50, 0);
  setPixelColor(3, 50, 50, 0);
  showLEDs();

  delay(500);

  setPixelColor(0, 50, 0, 0);
  setPixelColor(1, 50, 0, 0);
  setPixelColor(2, 50, 50, 0);
  setPixelColor(3, 50, 50, 0);
  showLEDs();

}

void dropFlag(){
  clearLED();

  setPixelColor(0, 0, 50, 0);
  setPixelColor(1, 0, 0, 0);
  setPixelColor(2, 0, 0, 0);
  setPixelColor(3, 0, 0, 0);
  showLEDs();

  delay(200);

  setPixelColor(0, 0, 0, 0);
  setPixelColor(1, 0, 50, 0);
  setPixelColor(2, 0, 0, 0);
  setPixelColor(3, 0, 0, 0);
  showLEDs();

  delay(200);

  setPixelColor(0, 0, 0, 0);
  setPixelColor(1, 0, 0, 0);
  setPixelColor(2, 0, 50, 0);
  setPixelColor(3, 0, 0, 0);
  showLEDs();

  delay(200);

  setPixelColor(0, 0, 0, 0);
  setPixelColor(1, 0, 0, 0);
  setPixelColor(2, 0, 0, 0);
  setPixelColor(3, 0, 50, 0);
  showLEDs();

  delay(200);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  delay(10);

  clearLED();
}


void loop() {
  
  forwardLED();

  turnLeftLED();

  turnRightLED();

  avoidObjectLED();

  parkingLED();
  
  dropFlag();

}