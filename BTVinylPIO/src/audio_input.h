#pragma once
#include "BluetoothA2DPSource.h"

void audioBegin();
int32_t audioRead(Frame *frame, int32_t frame_count);
