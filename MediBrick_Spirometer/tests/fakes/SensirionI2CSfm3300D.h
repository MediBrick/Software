#pragma once
#include "Arduino.h"
constexpr uint8_t SFM300_I2C_ADDRESS_0=0x40;
constexpr uint16_t NoError=0;
inline uint16_t flowStatus=0;
inline uint16_t flowReadUs=0;
struct SensirionI2CSfm3300D {
    void begin(TwoWire&, uint8_t) {}
    uint16_t readSerialNumber(uint32_t&) { return NoError; }
    uint16_t readArticleNumber(uint32_t&) { return NoError; }
    uint16_t readFlowCalibration(uint16_t&, uint16_t&) { return NoError; }
    uint16_t startContinuousMeasurement() { return NoError; }
    uint16_t readMeasurement(float &value) { testUs+=flowReadUs; value=3; return flowStatus; }
};
