#include "dsp.h"   // before Arduino.h on purpose
#include <Arduino.h>
#include <driver/i2s.h>
#include <driver/adc.h>
#include <soc/syscon_struct.h>
#include "audio_input.h"
#include "config.h"

static_assert(OVERSAMPLE == 1 || OVERSAMPLE == 2, "OVERSAMPLE must be 1 or 2");
static_assert(BUFFER_FRAMES >= 256 && BUFFER_FRAMES <= 2000, "BUFFER_FRAMES must be 256-2000");

constexpr size_t kRingFrames = 4096;
static dsp::FrameRing<kRingFrames> ring;
static dsp::DriftResampler<kRingFrames> resampler(ring, BUFFER_FRAMES);

static int chLeft, chRight;  // ADC channel numbers, worked out from the pins in config.h
static volatile uint32_t clipped = 0;
static volatile int peak = 0;

static int16_t toInt16(float v) {
  if (v > 32767.0f) { clipped = clipped + 1; return 32767; }
  if (v < -32768.0f) { clipped = clipped + 1; return -32768; }
  return (int16_t)lrintf(v);
}

// Runs forever on its own task: reads the ADC, cleans the signal up and
// puts finished frames into the ring. Bluetooth takes them out the other end.
static void adcTask(void *) {
  static uint16_t buf[512];
  dsp::Median3 medL, medR;
  dsp::DcBlocker dcL, dcR;
  dsp::Biquad lpL, lpR;
  dcL.setup(44100.0f, 5.0f);
  dcR.setup(44100.0f, 5.0f);
  lpL.lowpass(44100.0f, LOWPASS_HZ);
  lpR.lowpass(44100.0f, LOWPASS_HZ);

  int rawL = 0, rawR = 0;
  bool haveL = false, haveR = false;
  int accL = 0, accR = 0, count = 0;

  for (;;) {
    size_t bytes = 0;
    i2s_read(I2S_NUM_0, buf, sizeof(buf), &bytes, pdMS_TO_TICKS(50));
    int got = bytes / 2;

    for (int i = 0; i < got; i++) {
      int channel = buf[i] >> 12;  // each sample is tagged with its ADC channel
      int value = buf[i] & 0x0FFF;
      if (channel == chLeft) { rawL = value; haveL = true; }
      else if (channel == chRight) { rawR = value; haveR = true; }
      if (!haveL || !haveR) continue;
      haveL = haveR = false;

      // 1. remove single-sample spikes
      int l = USE_SPIKE_FILTER ? medL.push(rawL) : rawL;
      int r = USE_SPIKE_FILTER ? medR.push(rawR) : rawR;

      // 2. average readings (only when OVERSAMPLE = 2)
      accL += l;
      accR += r;
      if (++count < OVERSAMPLE) continue;
      float avgL = (float)accL / OVERSAMPLE;
      float avgR = (float)accR / OVERSAMPLE;
      accL = accR = count = 0;

      // 3. remove the 1.65 V bias, apply gain, trim the high-frequency hiss
      float outL = lpL.process(dcL.process(avgL) * AUDIO_GAIN);
      float outR = lpR.process(dcR.process(avgR) * AUDIO_GAIN);

      dsp::Frame16 f;
      f.l = toInt16(outL);
      f.r = toInt16(outR);
      int p = max(abs((int)f.l), abs((int)f.r));
      if (p > peak) peak = p;
      ring.push(f);
    }
  }
}

void audioBegin() {
  chLeft = digitalPinToAnalogChannel(AUDIO_LEFT_PIN);
  chRight = digitalPinToAnalogChannel(AUDIO_RIGHT_PIN);

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
  cfg.sample_rate = 44100 * 2 * OVERSAMPLE;  // left + right, each 44100 per second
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

  xTaskCreatePinnedToCore(adcTask, "adc", 6144, nullptr, 6, nullptr, 1);
}

// Called by the Bluetooth library whenever it needs more audio
int32_t audioRead(Frame *frame, int32_t frame_count) {
  static dsp::Frame16 tmp[1024];
  int32_t done = 0;
  while (done < frame_count) {
    int n = min((int32_t)1024, frame_count - done);
    resampler.render(tmp, n);
    for (int i = 0; i < n; i++) {
      frame[done + i].channel1 = tmp[i].l;
      frame[done + i].channel2 = tmp[i].r;
    }
    done += n;
  }
  return frame_count;
}

AudioStats audioStats() {
  AudioStats s;
  s.buffered = ring.size();
  s.underruns = resampler.underruns;
  s.flushes = resampler.flushes;
  s.clipped = clipped;
  s.peak = peak;
  s.ratePpm = resampler.ratePpm;
  peak = 0;
  return s;
}
