#pragma once
#include <Arduino.h>

// ============ >>> CHANGE HERE: devices to search for ============
// Exact Bluetooth names. Add or remove lines; the first one found wins.
constexpr const char *DEVICE_NAMES[] = {
  "WH-CH720N",
  "32340",
  "Reina's JBL Flip 7",
};

// ============ >>> CHANGE HERE: sound ============================
constexpr int VOLUME     = 100;  // 0-127
constexpr int AUDIO_GAIN = 8;    // 16 if the input is quiet

// ============ >>> CHANGE HERE: pins =============================
// Audio inputs must be one of: 32, 33, 34, 35, 36 (SVP), 39 (SVN)
constexpr int AUDIO_LEFT_PIN  = 34;
constexpr int AUDIO_RIGHT_PIN = 32;

// Button (other leg to GND). Must support wake-up and pull-up,
// e.g. 4, 13, 14, 25, 26, 27, 32, 33
constexpr gpio_num_t BUTTON_PIN = GPIO_NUM_13;

// LEDs: any output pin, e.g. 4, 13, 14, 16-19, 21-23, 25-27, 32, 33
constexpr int BLUE_LED_PIN  = 14;
constexpr int WHITE_LED_PIN = 26;

constexpr bool  USE_SPIKE_FILTER = true;
constexpr float LOWPASS_HZ       = 15000;  // 0 = off, 12000 = softer
constexpr int   OVERSAMPLE       = 1;      // 1 or 2
constexpr int   BUFFER_FRAMES    = 1024;
constexpr bool  DEBUG_AUDIO      = true;