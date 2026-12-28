#pragma once

#include <Arduino.h>

class UUtzinger_ELVH {
public:
  enum class TransferFunction : uint8_t { A, B, C, D };
  struct Configuration {
    uint8_t address;
    float pressureMin, pressureMax;
    TransferFunction transferFunction;
  };
  struct Sample {
    float pressure, temperature_C;
    uint16_t pressureCounts, temperatureCounts;
  };

  static constexpr int8_t kOk = 0, kNoNewData = 1, kInvalidConfiguration = -1, kBusError = -2;
  static inline int8_t beginStatus = kOk, readStatus = kOk;
  static inline float testPressure = 0;

  static uint8_t addressForInterface(char code) { return 0x28 + (code - '2') * 16; }
  int8_t begin(TwoWire&, const Configuration&) { return beginStatus; }
  int8_t readSample(Sample& sample) {
    if (readStatus == kOk) sample = {testPressure, 21.0f, 8169, 0};
    return readStatus;
  }
};
