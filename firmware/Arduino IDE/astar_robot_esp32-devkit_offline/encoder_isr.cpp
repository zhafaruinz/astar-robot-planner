#include <Arduino.h>
#include <stdint.h>
extern volatile int32_t gTicksL;
extern volatile int32_t gTicksR;

void IRAM_ATTR isrEncLeft()  { gTicksL = gTicksL + 1; }
void IRAM_ATTR isrEncRight() { gTicksR = gTicksR + 1; }
