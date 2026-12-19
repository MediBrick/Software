#pragma once

#include <stddef.h>
#include <stdint.h>
#include "hal/adc_types.h"

struct DriverDiagnostics;

namespace TemperatureAdc {

constexpr uint32_t MAX_FRAME_BYTES = 4092;

struct Config {
  const adc_channel_t* channel_map;
  uint8_t channels;
  uint16_t out_rate;
  uint16_t bin_size;
  uint8_t bit_width;
  uint8_t attenuation;
  bool half_bridge;
};

struct Batch {
  // The module owns the millivolt samples through the next ADC read.
  const int16_t* samples = nullptr;
  size_t bins = 0;
  size_t values_per_bin = 0;
};

struct Statistics {
  uint64_t accepted_bins = 0;
  int64_t last_bin_us = 0;
  int64_t max_drain_gap_us = 0;
  int64_t max_drain_time_us = 0;
  uint32_t measured_bins = 0;
  int64_t measured_window_us = 0;
};

bool start(const Config& config);
void stop();
Batch readBins();
bool isRunning();
size_t binsPerFrame();
const Statistics& statistics();
const DriverDiagnostics& driverDiagnostics();

}  // namespace TemperatureAdc
