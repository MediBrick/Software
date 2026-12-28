#pragma once
#include <cstdint>
inline uint64_t testUs;
inline uint32_t micros() { return testUs; }
inline uint32_t millis() { return testUs / 1000; }
class TwoWire {};
