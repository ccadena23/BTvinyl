#pragma once

void controlsBegin();
bool wokeFromButton();
bool buttonPressed();           // true once per press
void updateLeds(bool connected);
void powerOff();                // does not return
