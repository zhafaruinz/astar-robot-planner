#pragma once
#include <stdint.h>

// Incremental / Photoelectric Encoder Reader via HAL atomic access.

class IncrementalEncoderPair {
public:
  volatile int32_t* leftPtr;
  volatile int32_t* rightPtr;

  void attach(uint8_t leftPin, void (*leftIsr)(), volatile int32_t* lPtr,
              uint8_t rightPin, void (*rightIsr)(), volatile int32_t* rPtr) {
    leftPtr = lPtr;
    rightPtr = rPtr;
    hal::attachEncoderIsr(leftPin, leftIsr);
    hal::attachEncoderIsr(rightPin, rightIsr);
  }

  int32_t readLeft() const {
    return hal::readAtomicInt32(leftPtr);
  }

  int32_t readRight() const {
    return hal::readAtomicInt32(rightPtr);
  }
};
