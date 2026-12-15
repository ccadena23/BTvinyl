#include <Arduino.h>
#include "audio_input.h"
#include "bt_link.h"
#include "controls.h"

void setup() {
  Serial.begin(115200);
  Serial.printf("Boot, reset reason=%d\n", (int)esp_reset_reason());
  controlsBegin();

  // After power-up or reset, stay off until the button is pressed
  if (!wokeFromButton()) {
    Serial.println("Off. Press the button to start.");
    Serial.flush();
    powerOff();
  }

  Serial.println("On. Connecting...");
  updateLeds(false);
  audioBegin();
  btConnect();
}

void loop() {
  if (buttonPressed()) {
    Serial.println("Turning off.");
    btDisconnect();
    Serial.flush();
    powerOff();
  }
  updateLeds(btConnected());
  delay(10);
}
