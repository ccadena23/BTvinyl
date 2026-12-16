#pragma once
#include "BluetoothA2DPSource.h"

struct AudioStats {
  uint32_t buffered;   // frames waiting in the smoothing buffer
  uint32_t underruns;  // times the buffer ran dry
  uint32_t flushes;    // times a backlog was thrown away
  uint32_t clipped;    // samples that hit full scale (gain too high)
  int peak;            // loudest sample since the last call (max 32767)
  float ratePpm;       // speed correction between ADC and Bluetooth clocks
};

void audioBegin();
int32_t audioRead(Frame *frame, int32_t frame_count);
AudioStats audioStats();
