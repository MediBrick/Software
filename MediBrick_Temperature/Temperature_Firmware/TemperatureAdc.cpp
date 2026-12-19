#include <Arduino.h>
#include <algorithm>
#include "esp_timer.h"
#include "soc/soc_caps.h"

// Keep AudioTools' logger and its RingBuffer in their own translation unit.
#define USE_AUDIOTOOLS_NS false
#define USE_AUDIO_LOGGING false
#include "AudioTools.h"
#undef LOGD
#undef LOGI
#undef LOGW
#undef LOGE
#undef LOG_LEVEL
#undef USE_AUDIO_LOGGING
#include "TemperatureAdc.h"
#include "DriverDiagnostics.h"

#if defined(CONFIG_IDF_TARGET_ESP32C5)
  #include "esp_adc/adc_cali_scheme.h"
#endif

namespace TemperatureAdc {
namespace {

using audio_tools::AnalogAudioStream;
using audio_tools::Bin;
using audio_tools::ChannelBinDiff;
using audio_tools::ConverterStream;
using audio_tools::RX_MODE;

constexpr size_t MAX_FRAME_SAMPLES = MAX_FRAME_BYTES / SOC_ADC_DIGI_RESULT_BYTES;
constexpr size_t PREFERRED_READ_BYTES = 2048;
constexpr uint8_t CONVERTED_BITS = 16;
constexpr int64_t RATE_WINDOW_US = 1000000;

DriverDiagnostics adc_driver;
Statistics adc_statistics;
int64_t last_drain_start_us = -1;
int64_t rate_window_start_us = 0;
uint32_t rate_window_bins = 0;
bool running = false;
bool half_bridge = false;
size_t values_per_bin = 0;
size_t bins_per_frame = 1;
size_t read_bytes = 0;
int16_t process_buffer[MAX_FRAME_SAMPLES];

#if defined(CONFIG_IDF_TARGET_ESP32C5)
// AudioTools returns raw scans in the configured channel order. Apply the C5's
// per-channel calibration before the voltage samples reach either binning stream.
class Esp32C5AdcStream : public AnalogAudioStream {
public:
  bool begin(audio_tools::AnalogConfig config) {
    config.adc_conversion_mode = ADC_CONV_SINGLE_UNIT_1;
    config.adc_calibration_active = false;
    for (int i = 0; i < config.channels; ++i) {
      adc_cali_curve_fitting_config_t calibration = {};
      calibration.unit_id = config.adc_unit;
      calibration.chan = config.adc_channels[i];
      calibration.atten = (adc_atten_t)config.adc_attenuation;
      calibration.bitwidth = (adc_bitwidth_t)config.adc_bit_width;
      const esp_err_t error = adc_cali_create_scheme_curve_fitting(&calibration, &handles[i]);
      if (error != ESP_OK) {
        adc_driver.fail("ADC", "ADC1 calibration setup", {esp_err_to_name(error), error}, LOG_LEVEL_ERROR);
        end();
        return false;
      }
    }
    if (!AnalogAudioStream::begin(config)) {
      adc_driver.fail("ADC", "start", {"AudioTools begin result", 0}, LOG_LEVEL_ERROR);
      end();
      return false;
    }
    channels = config.channels;
    return true;
  }

  void end() override {
    AnalogAudioStream::end();
    for (auto& handle : handles) {
      if (handle != nullptr) {
        adc_cali_delete_scheme_curve_fitting(handle);
        handle = nullptr;
      }
    }
    channels = 0;
  }

  size_t readBytes(uint8_t* data, size_t len) override {
    const size_t bytes = AnalogAudioStream::readBytes(data, len);
    auto* samples = reinterpret_cast<int16_t*>(data);
    for (size_t i = 0; i < bytes / sizeof(*samples); ++i) {
      int millivolts;
      const esp_err_t error = adc_cali_raw_to_voltage(handles[i % channels], samples[i], &millivolts);
      if (error != ESP_OK) {
        adc_driver.fail("ADC", "scan calibration", {esp_err_to_name(error), error});
        return 0;
      }
      samples[i] = millivolts;
    }
    return bytes;
  }

private:
  adc_cali_handle_t handles[6] = {};
  size_t channels = 0;
};

#endif

auto& adcInput() {
  // AudioTools can log from the constructor. Wait until setup() has initialized USB serial and logging.
#if defined(CONFIG_IDF_TARGET_ESP32C5)
  static Esp32C5AdcStream input;
#else
  static AnalogAudioStream input;
#endif
  return input;
}

ChannelBinDiff bindiffer;
Bin binner;

ConverterStream<int16_t>& convertedStream() {
  static ConverterStream<int16_t> full_bridge(adcInput(), bindiffer);
  static ConverterStream<int16_t> half_bridge_stream(adcInput(), binner);
  return half_bridge ? half_bridge_stream : full_bridge;
}

void recordDrain(int64_t start_us, int64_t end_us, size_t bins) {
  if (last_drain_start_us >= 0) {
    adc_statistics.max_drain_gap_us = std::max(adc_statistics.max_drain_gap_us, start_us - last_drain_start_us);
  }
  last_drain_start_us = start_us;
  adc_statistics.max_drain_time_us = std::max(adc_statistics.max_drain_time_us, end_us - start_us);

  // Each batch shares its foreground read-completion time.
  adc_statistics.accepted_bins += bins;
  if (bins != 0) adc_statistics.last_bin_us = end_us;
  rate_window_bins += bins;
  const int64_t elapsed_us = end_us - rate_window_start_us;
  if (elapsed_us >= RATE_WINDOW_US) {
    adc_statistics.measured_bins = rate_window_bins;
    adc_statistics.measured_window_us = elapsed_us;
    rate_window_start_us = end_us;
    rate_window_bins = 0;
  }
}

}  // namespace

bool start(const Config& config) {
  const auto channels = config.channels;
  const auto bin = config.bin_size;
  const size_t samples_per_bin = size_t(channels) * bin;
  if (!config.channel_map || channels < 2 || channels > 6 || channels % 2 ||
      samples_per_bin == 0 || samples_per_bin > MAX_FRAME_SAMPLES) return false;

  stop();
  auto& input = adcInput();

  // Prefer multiple bins per read when they fit in one DMA frame.
  bins_per_frame = std::max<size_t>(1, std::min(PREFERRED_READ_BYTES / (samples_per_bin * sizeof(int16_t)),
                                               MAX_FRAME_SAMPLES / samples_per_bin));
  const size_t adc_samples = samples_per_bin * bins_per_frame;
  read_bytes = adc_samples * sizeof(int16_t);

  auto adc_config = input.defaultConfig(RX_MODE);
  adc_config.sample_rate = uint32_t(config.out_rate) * bin;
  adc_config.channels = channels;
  adc_config.adc_bit_width = config.bit_width;
  adc_config.buffer_size = adc_samples;
  adc_config.adc_calibration_active = true;
  adc_config.is_auto_center_read = false;
  adc_config.adc_attenuation = config.attenuation;
  adc_config.timeout = 0; // Nonblocking so the foreground can service the links.
  for (uint8_t i = 0; i < channels; ++i) adc_config.adc_channels[i] = config.channel_map[i];

  if (!input.begin(adc_config)) {
#if !defined(CONFIG_IDF_TARGET_ESP32C5)
    adc_driver.fail("ADC", "start", {"AudioTools begin result", 0}, LOG_LEVEL_ERROR);
#endif
    return false;
  }

  bindiffer.setChannels(channels);
  bindiffer.setBits(CONVERTED_BITS);
  bindiffer.setBinSize(bin); // Also clears the partial bin.
  bindiffer.setAverage(true);
  binner.setChannels(channels);
  binner.setBits(CONVERTED_BITS);
  binner.setBinSize(bin);
  binner.setAverage(true);
  half_bridge = config.half_bridge;
  values_per_bin = half_bridge ? channels : channels / 2;
  adc_statistics = {};
  last_drain_start_us = -1;
  rate_window_start_us = esp_timer_get_time();
  rate_window_bins = 0;
  running = true;
  return true;
}

void stop() {
  if (!running) return;
  adcInput().end();
  running = false;
}

Batch readBins() {
  if (!running) return {};
  const int64_t start_us = esp_timer_get_time();
  const size_t bytes = convertedStream().readBytes(reinterpret_cast<uint8_t*>(process_buffer), read_bytes);
  const int64_t end_us = esp_timer_get_time();
  const size_t bins = bytes / sizeof(int16_t) / values_per_bin;
  recordDrain(start_us, end_us, bins);
  if (bins) adc_driver.recover("ADC");
  return {process_buffer, bins, values_per_bin};
}

bool isRunning() { return running; }
size_t binsPerFrame() { return bins_per_frame; }
const Statistics& statistics() { return adc_statistics; }
const DriverDiagnostics& driverDiagnostics() { return adc_driver; }

}  // namespace TemperatureAdc
