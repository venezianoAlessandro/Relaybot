#include <Arduino.h>

#include <Adafruit_NeoPixel.h>
// you need to install "Adafruit Neopixel" lib to use this code

#define LED_PIN 7
#define LED_COUNT 4

Adafruit_NeoPixel pixels(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

void setup() {
  pixels.begin();
  pixels.setBrightness(20);

  pixels.setPixelColor(0, pixels.Color(255, 125, 150));
  pixels.setPixelColor(1, pixels.Color(255, 125, 150));
  pixels.setPixelColor(2, pixels.Color(255, 125, 150));
  pixels.setPixelColor(3, pixels.Color(255, 125, 150));

  pixels.show();
}

void loop() {

}