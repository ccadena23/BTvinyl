// #include <Arduino.h>
// #include <driver/i2s.h>
// #include <driver/adc.h>
// #include "BluetoothA2DPSource.h"

// BluetoothA2DPSource a2dp_source;

// volatile uint32_t calls = 0, samples = 0;
// volatile int lo = 4095, hi = 0;

// int32_t get_audio(Frame *frame, int32_t frame_count) {
//   calls++;
//   static uint16_t buf[128];
//   static float dc = 2048;
//   int done = 0;

//   while (done < frame_count) {
//     int want = min((int)(frame_count - done), 128);
//     size_t bytes = 0;
//     i2s_read(I2S_NUM_0, buf, want * 2, &bytes, pdMS_TO_TICKS(5));
//     int got = bytes / 2;
//     if (got == 0) break;

//     for (int i = 0; i < got; i++) {
//       int j = (i ^ 1) < got ? (i ^ 1) : i;  // ADC samples arrive in swapped pairs
//       int raw = buf[j] & 0x0FFF;
//       if (raw < lo) lo = raw;
//       if (raw > hi) hi = raw;
//       samples++;
//       dc += (raw - dc) * 0.001f;
//       int16_t s = constrain((int)((raw - dc) * 8), -32768, 32767);
//       frame[done].channel1 = frame[done].channel2 = s;
//       done++;
//     }
//   }
//   for (; done < frame_count; done++) frame[done].channel1 = frame[done].channel2 = 0;
//   return frame_count;
// }

// void setup() {
//   Serial.begin(115200);
//   Serial.println("Starting...");

//   i2s_config_t cfg = {};
//   cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
//   cfg.sample_rate = 44100;
//   cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
//   cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
//   cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
//   cfg.dma_buf_count = 8;
//   cfg.dma_buf_len = 256;

//   i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
//   adc1_config_channel_atten(ADC1_CHANNEL_6, ADC_ATTEN_DB_11);  // GPIO34
//   i2s_set_adc_mode(ADC_UNIT_1, ADC1_CHANNEL_6);
//   i2s_adc_enable(I2S_NUM_0);

//   a2dp_source.set_data_callback_in_frames(get_audio);
//   a2dp_source.set_volume(100);
//   a2dp_source.start("Reina's JBL Flip 7");
// }

// void loop() {
//   Serial.printf("calls=%u samples=%u min=%d max=%d\n",
//                 (unsigned)calls, (unsigned)samples, lo, hi);
//   calls = 0; samples = 0; lo = 4095; hi = 0;
//   delay(1000);
// }

// // #include <Arduino.h>

// // void setup() {
// //   Serial.begin(115200);
// // }

// // void loop() {
// //   Serial.printf("raw=%d  mV=%d\n",
// //                 (int)analogRead(34), (int)analogReadMilliVolts(34));
// //   delay(500);
// // }

#include <Arduino.h>
#include <driver/i2s.h>
#include <driver/adc.h>
#include <soc/syscon_struct.h>
#include "BluetoothA2DPSource.h"

BluetoothA2DPSource a2dp_source;

volatile uint32_t frames = 0;
volatile int loL = 4095, hiL = 0, loR = 4095, hiR = 0;

int32_t get_audio(Frame *frame, int32_t frame_count) {
  static uint16_t buf[256];
  static float dcL = 2048, dcR = 2048;
  static int rawL = 0, rawR = 0;
  static bool haveL = false, haveR = false;
  int done = 0;
  int remaining = frame_count * 2;  // one left + one right sample per frame

  while (remaining > 0 && done < frame_count) {
    size_t bytes = 0;
    i2s_read(I2S_NUM_0, buf, min(remaining, 256) * 2, &bytes, pdMS_TO_TICKS(5));
    int got = bytes / 2;
    if (got == 0) break;
    remaining -= got;

    for (int i = 0; i < got && done < frame_count; i++) {
      int channel = buf[i] >> 12;  // each sample is tagged with its ADC channel
      int value = buf[i] & 0x0FFF;
      if (channel == ADC1_CHANNEL_6) { rawL = value; haveL = true; }
      if (channel == ADC1_CHANNEL_7) { rawR = value; haveR = true; }
      if (!haveL || !haveR) continue;
      haveL = haveR = false;

      if (rawL < loL) loL = rawL;
      if (rawL > hiL) hiL = rawL;
      if (rawR < loR) loR = rawR;
      if (rawR > hiR) hiR = rawR;

      dcL += (rawL - dcL) * 0.001f;
      dcR += (rawR - dcR) * 0.001f;
      frame[done].channel1 = constrain((int)((rawL - dcL) * 8), -32768, 32767);
      frame[done].channel2 = constrain((int)((rawR - dcR) * 8), -32768, 32767);
      done++;
      frames++;
    }
  }
  for (; done < frame_count; done++) frame[done].channel1 = frame[done].channel2 = 0;
  return frame_count;
}

void on_connection(esp_a2d_connection_state_t state, void *) {
  Serial.printf("[%lu s] connection: %s\n", millis() / 1000, a2dp_source.to_str(state));
}

void setup() {
  Serial.begin(115200);
  Serial.printf("Boot, reset reason=%d\n", (int)esp_reset_reason());

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
  cfg.sample_rate = 88200;  // 44100 per channel
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 512;

  i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  adc1_config_channel_atten(ADC1_CHANNEL_6, ADC_ATTEN_DB_11);  // IO34, left
  adc1_config_channel_atten(ADC1_CHANNEL_7, ADC_ATTEN_DB_11);  // IO35, right
  i2s_set_adc_mode(ADC_UNIT_1, ADC1_CHANNEL_6);
  i2s_adc_enable(I2S_NUM_0);

  // Alternate between the two channels (12-bit, 11 dB); must follow i2s_adc_enable
  SYSCON.saradc_ctrl.sar1_patt_len = 1;              // two entries (length - 1)
  SYSCON.saradc_sar1_patt_tab[0] = 0x6F7F0000;       // channel 6, then 7
  SYSCON.saradc_ctrl.sar1_patt_p_clear = 1;
  SYSCON.saradc_ctrl.sar1_patt_p_clear = 0;

  a2dp_source.set_on_connection_state_changed(on_connection);
  a2dp_source.set_auto_reconnect(true);
  a2dp_source.set_data_callback_in_frames(get_audio);
  a2dp_source.set_volume(100);
  a2dp_source.start("Reina's JBL Flip 7");
}

void loop() {
  Serial.printf("frames=%u  L: %d-%d  R: %d-%d\n",
                (unsigned)frames, loL, hiL, loR, hiR);
  frames = 0; loL = loR = 4095; hiL = hiR = 0;
  delay(1000);
}