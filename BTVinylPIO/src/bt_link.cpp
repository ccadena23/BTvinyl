#include <cstring>
#include "BluetoothA2DPSource.h"
#include "audio_input.h"   // declares audioRead
#include "bt_link.h"
#include "config.h"

static BluetoothA2DPSource a2dp_source;

static void onConnection(esp_a2d_connection_state_t state, void *) {
  Serial.printf("[%lu s] connection: %s\n", millis() / 1000, a2dp_source.to_str(state));
}

// Called for each device seen; true means "connect to this one"
static bool onDeviceFound(const char *name, esp_bd_addr_t address, int rssi) {
  Serial.printf("Found: '%s' rssi=%d\n", name, rssi);
  for (const char *wanted : DEVICE_NAMES) {
    if (strcmp(name, wanted) == 0) return true;
  }
  return false;
}

void btConnect() {
  a2dp_source.set_on_connection_state_changed(onConnection);
  a2dp_source.set_ssid_callback(onDeviceFound);
  a2dp_source.set_ssp_enabled(true);
  a2dp_source.clean_last_connection();
  a2dp_source.set_auto_reconnect(false);
  a2dp_source.set_data_callback_in_frames(audioRead);
  a2dp_source.set_volume(VOLUME);
  a2dp_source.start(DEVICE_NAMES[0]);
}

void btDisconnect() {
  a2dp_source.set_auto_reconnect(false);
  if (!a2dp_source.is_connected()) return;

  a2dp_source.disconnect();
  uint32_t start = millis();
  while (a2dp_source.is_connected() && millis() - start < 2000) delay(20);
  delay(200);
}

bool btConnected() {
  return a2dp_source.is_connected();
}
