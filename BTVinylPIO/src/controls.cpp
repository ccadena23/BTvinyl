#include <Arduino.h>
#include <esp_sleep.h>
#include <driver/rtc_io.h>
#include "config.h"
#include "controls.h"

static void waitForRelease() {
  uint32_t released = millis();
  while (millis() - released < 50) {
    if (digitalRead(BUTTON_PIN) == LOW) released = millis();
    delay(5);
  }
}

void controlsBegin() {
  rtc_gpio_deinit(BUTTON_PIN);  // hand the pin back after deep sleep
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BLUE_LED_PIN, OUTPUT);
  pinMode(WHITE_LED_PIN, OUTPUT);
}

bool wokeFromButton() {
  return esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
}

bool buttonPressed() {
  static bool stable = HIGH, last = HIGH;
  static uint32_t changed = 0;
  static bool armed = false;  // ignore the press that woke us

  bool now = digitalRead(BUTTON_PIN);
  if (now != last) { last = now; changed = millis(); }
  if (millis() - changed < 40) return false;

  if (!armed) { armed = (now == HIGH); stable = now; return false; }
  if (now == stable) return false;
  stable = now;
  return stable == LOW;
}

void updateLeds(bool connected) {
  digitalWrite(WHITE_LED_PIN, HIGH);
  bool blink = (millis() / 300) % 2;
  digitalWrite(BLUE_LED_PIN, connected || blink);
}

void powerOff() {
  digitalWrite(BLUE_LED_PIN, LOW);
  digitalWrite(WHITE_LED_PIN, LOW);
  waitForRelease();  // otherwise we would wake straight back up

  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  rtc_gpio_pullup_en(BUTTON_PIN);
  rtc_gpio_pulldown_dis(BUTTON_PIN);
  esp_sleep_enable_ext0_wakeup(BUTTON_PIN, 0);  // wake when pressed
  esp_deep_sleep_start();
}
