// UNO R4 base station for Relaybot.
// The USB-C port goes to the PC. HC-12 TXD goes to D8 or D0, and D1/TX goes to HC-12 RXD.

#include <Arduino.h>

#if defined(ARDUINO_UNOR4_WIFI) && __has_include("wifi_secrets.h")
#include <WiFiS3.h>
#include "wifi_secrets.h"
#define RELAYBOT_WIFI_BASE

WiFiServer wifiServer(5000);
WiFiClient wifiClient;
bool wifiStarted = false;
bool wifiClientActive = false;
#endif

constexpr unsigned long BAUD = 9600;
constexpr uint8_t RADIO_RX_PIN = 8;
constexpr uint8_t UART_RX_PIN = 0;
constexpr uint8_t RADIO_TX_PIN = 1;
constexpr unsigned long BIT_US = (1000000UL + BAUD / 2) / BAUD;
constexpr uint8_t BUFFER_SIZE = 128;
volatile uint8_t receivedBytes[BUFFER_SIZE];
volatile uint8_t receiveHead = 0;
volatile uint8_t receiveTail = 0;

bool readRadioBit(unsigned long time) {
    while (static_cast<long>(micros() - time) < 0) {
    }
    return digitalRead(RADIO_RX_PIN) == HIGH;
}

void receiveRadioByte() {
    // D8 is a GPIO interrupt, so sample each UART bit near its center.
    unsigned long sampleAt = micros() + BIT_US / 2;
    if (readRadioBit(sampleAt)) {
        return;
    }

    uint8_t value = 0;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        sampleAt += BIT_US;
        if (readRadioBit(sampleAt)) {
            value |= 1U << bit;
        }
    }
    if (!readRadioBit(sampleAt + BIT_US)) {
        return;
    }

    // Keep USB writes out of the interrupt. Drop a byte if the queue fills.
    const uint8_t next = (receiveHead + 1) % BUFFER_SIZE;
    if (next != receiveTail) {
        receivedBytes[receiveHead] = value;
        receiveHead = next;
    }
}

void setup() {
    Serial.begin(BAUD);
    Serial1.begin(BAUD, SERIAL_8N1);
    pinMode(RADIO_RX_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(RADIO_RX_PIN), receiveRadioByte, FALLING);
#ifdef RELAYBOT_WIFI_BASE
#if defined(RELAYBOT_HOME_SSID) && defined(RELAYBOT_HOME_PASSWORD)
    // Join the same network as the PC so it can keep its internet connection.
    wifiStarted = WiFi.begin(RELAYBOT_HOME_SSID, RELAYBOT_HOME_PASSWORD) == WL_CONNECTED;
#else
    // Without home network settings, create a private access point.
    WiFi.config(IPAddress(192, 168, 4, 1));
    wifiStarted = WiFi.beginAP("RelaybotBase", RELAYBOT_WIFI_PASSWORD) == WL_AP_LISTENING;
#endif
    if (wifiStarted) {
        wifiServer.begin();
    }
#endif
}

void testJumper() {
    // Disconnect the radio signal wires and jumper D1 to D8 or D0.
    Serial1.flush();
    detachInterrupt(digitalPinToInterrupt(RADIO_RX_PIN));
    Serial1.end();
    pinMode(RADIO_TX_PIN, OUTPUT);
    pinMode(RADIO_RX_PIN, INPUT_PULLUP);
    pinMode(UART_RX_PIN, INPUT_PULLUP);

    digitalWrite(RADIO_TX_PIN, HIGH);
    delay(2);
    const bool txHigh = digitalRead(RADIO_TX_PIN) == HIGH;
    const bool d8High = digitalRead(RADIO_RX_PIN) == HIGH;
    const bool d0High = digitalRead(UART_RX_PIN) == HIGH;
    digitalWrite(RADIO_TX_PIN, LOW);
    delay(2);
    const bool txLow = digitalRead(RADIO_TX_PIN) == LOW;
    const bool d8Low = digitalRead(RADIO_RX_PIN) == LOW;
    const bool d0Low = digitalRead(UART_RX_PIN) == LOW;
    digitalWrite(RADIO_TX_PIN, HIGH);

    Serial1.begin(BAUD, SERIAL_8N1);
    attachInterrupt(digitalPinToInterrupt(RADIO_RX_PIN), receiveRadioByte, FALLING);
    Serial.print("BASE,");
    Serial.print(txHigh && txLow ? "D1=OK" : "D1=FAIL");
    Serial.print(d8High && d8Low ? ",D8=OK" : ",D8=FAIL");
    Serial.println(d0High && d0Low ? ",D0=OK" : ",D0=FAIL");
}

void testInputs() {
    // With the radio disconnected, each input reads HIGH open and LOW on GND.
    Serial1.flush();
    detachInterrupt(digitalPinToInterrupt(RADIO_RX_PIN));
    Serial1.end();
    pinMode(UART_RX_PIN, INPUT_PULLUP);
    pinMode(RADIO_RX_PIN, INPUT_PULLUP);
    delay(2);
    const bool d0High = digitalRead(UART_RX_PIN) == HIGH;
    const bool d8High = digitalRead(RADIO_RX_PIN) == HIGH;
    Serial1.begin(BAUD, SERIAL_8N1);
    attachInterrupt(digitalPinToInterrupt(RADIO_RX_PIN), receiveRadioByte, FALLING);
    Serial.print(d0High ? "BASE,D0=HIGH" : "BASE,D0=LOW");
    Serial.println(d8High ? ",D8=HIGH" : ",D8=LOW");
}

void handleUsb() {
    // '?' checks the base over USB without sending anything to the HC-12.
    if (Serial.available() > 0) {
        const uint8_t command = static_cast<uint8_t>(Serial.read());
        if (command == '?') {
            Serial.println("BASE,READY,D8,D0");
        } else if (command == '@') {
#ifdef RELAYBOT_WIFI_BASE
            if (wifiStarted) {
                Serial.print("BASE,WIFI,");
                Serial.println(WiFi.localIP());
            } else {
                Serial.println("BASE,WIFI,NOT_CONNECTED");
            }
#else
            Serial.println("BASE,WIFI,DISABLED");
#endif
        } else if (command == '!') {
            testJumper();
        } else if (command == '#') {
            testInputs();
        } else {
            Serial1.write(command);
        }
    }
}

#ifdef RELAYBOT_WIFI_BASE
void handleWifi() {
    if (!wifiStarted) {
        return;
    }
    if (wifiClientActive && !wifiClient.connected()) {
        wifiClient.stop();
        wifiClientActive = false;
        Serial1.write('X');
    }
    if (!wifiClientActive) {
        wifiClient = wifiServer.accept();
        wifiClientActive = static_cast<bool>(wifiClient);
    }
    if (wifiClientActive && wifiClient.available() > 0) {
        const int command = wifiClient.read();
        if (command >= 0) {
            Serial1.write(static_cast<uint8_t>(command));
        }
    }
}
#endif

void forwardRadioData() {
    uint8_t data[64];
    size_t size = 0;
    while (size < sizeof(data)) {
        if (receiveTail != receiveHead) {
            data[size++] = receivedBytes[receiveTail];
            receiveTail = (receiveTail + 1) % BUFFER_SIZE;
        } else if (Serial1.available() > 0) {
            const int received = Serial1.read();
            if (received >= 0) {
                data[size++] = static_cast<uint8_t>(received);
            }
        } else {
            break;
        }
    }
    if (size == 0) {
        return;
    }
    if (Serial) {
        Serial.write(data, size);
    }
#ifdef RELAYBOT_WIFI_BASE
    if (wifiClientActive) {
        wifiClient.write(data, size);
    }
#endif
}

void loop() {
    handleUsb();
#ifdef RELAYBOT_WIFI_BASE
    handleWifi();
#endif
    forwardRadioData();
}
