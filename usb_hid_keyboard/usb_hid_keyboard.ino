#include "USB.h"
#include "USBHIDKeyboard.h"

USBHIDKeyboard Keyboard;

// GPIO0 is the BOOT button on many ESP32-S3 development boards.
constexpr int kButtonPin = 0;
constexpr unsigned long kDebounceMs = 30;

bool lastReading = HIGH;
bool stableState = HIGH;
unsigned long lastChangeMs = 0;

void setup() {
  pinMode(kButtonPin, INPUT_PULLUP);
  Keyboard.begin();
  USB.begin();
}

void loop() {
  const bool reading = digitalRead(kButtonPin);
  if (reading != lastReading) {
    lastChangeMs = millis();
    lastReading = reading;
  }

  if (reading != stableState && millis() - lastChangeMs >= kDebounceMs) {
    stableState = reading;
    if (stableState == LOW) {
      Keyboard.println("Hello from ESP32-S3!");
    }
  }
}
