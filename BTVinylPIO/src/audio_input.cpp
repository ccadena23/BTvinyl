#include <driver/i2s.h>
#include <driver/adc.h>
#include <soc/syscon_struct.h>
#include "audio_input.h"
#include "config.h"

// ADC channel numbers, worked out from the pins in config.h
static int chLeft, chRight;

void audioBegin() {
  chLeft = digitalPinToAnalogChannel(AUDIO_LEFT_PIN);
  chRight = digitalPinToAnalogChannel(AUDIO_RIGHT_PIN);

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
  cfg.sample_rate = 88200;  // 44100 per channel
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 512;

  i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  adc1_config_channel_atten((adc1_channel_t)chLeft, ADC_ATTEN_DB_11);
  adc1_config_channel_atten((adc1_channel_t)chRight, ADC_ATTEN_DB_11);
  i2s_set_adc_mode(ADC_UNIT_1, (adc1_channel_t)chLeft);
  i2s_adc_enable(I2S_NUM_0);

  // Alternate between the two channels; must follow i2s_adc_enable
  SYSCON.saradc_ctrl.sar1_patt_len = 1;
  // Each byte: channel number, then 0xF (12-bit, 11 dB)
  SYSCON.saradc_sar1_patt_tab[0] =
      ((uint32_t)(chLeft << 4 | 0xF) << 24) | ((uint32_t)(chRight << 4 | 0xF) << 16);
  SYSCON.saradc_ctrl.sar1_patt_p_clear = 1;
  SYSCON.saradc_ctrl.sar1_patt_p_clear = 0;
}

int32_t audioRead(Frame *frame, int32_t frame_count) {
  static uint16_t buf[256];
  static float dcL = 2048, dcR = 2048;
  static int rawL = 0, rawR = 0;
  static bool haveL = false, haveR = false;
  int done = 0;
  int remaining = frame_count * 2;

  while (remaining > 0 && done < frame_count) {
    size_t bytes = 0;
    i2s_read(I2S_NUM_0, buf, min(remaining, 256) * 2, &bytes, pdMS_TO_TICKS(5));
    int got = bytes / 2;
    if (got == 0) break;
    remaining -= got;

    for (int i = 0; i < got && done < frame_count; i++) {
      int channel = buf[i] >> 12;
      int value = buf[i] & 0x0FFF;
      if (channel == chLeft) { rawL = value; haveL = true; }
      if (channel == chRight) { rawR = value; haveR = true; }
      if (!haveL || !haveR) continue;
      haveL = haveR = false;

      dcL += (rawL - dcL) * 0.001f;
      dcR += (rawR - dcR) * 0.001f;
      frame[done].channel1 = constrain((int)((rawL - dcL) * AUDIO_GAIN), -32768, 32767);
      frame[done].channel2 = constrain((int)((rawR - dcR) * AUDIO_GAIN), -32768, 32767);
      done++;
    }
  }
  for (; done < frame_count; done++) frame[done].channel1 = frame[done].channel2 = 0;
  return frame_count;
}
