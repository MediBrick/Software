#pragma once

#include <Arduino.h>
#include <logger.h>

struct DriverError {
  const char* status = nullptr;
  int code = 0;

  explicit operator bool() const { return status != nullptr; }
};

struct DriverDiagnostics {
  static constexpr uint32_t REPORT_INTERVAL_MS = 5000;
  const char* operation = nullptr;
  DriverError error;
  uint32_t failures = 0;
  bool fault_active = false;
  uint32_t last_report_ms = 0;
  bool reported_before = false;
  bool reported_this_outage = false;

  void fail(const char* driver, const char* failed_operation, DriverError result, int level = LOG_LEVEL_WARN) {
    operation = failed_operation;
    error = result;
    ++failures;
    const uint32_t now_ms = millis();
    if (!fault_active && (!reported_before || now_ms - last_report_ms >= REPORT_INTERVAL_MS)) {
      if (level == LOG_LEVEL_INFO) LOGI("%s %s failed (%s %d); retrying", driver, operation, error.status, error.code);
      else if (level == LOG_LEVEL_ERROR) LOGE("%s %s failed (%s %d)", driver, operation, error.status, error.code);
      else LOGW("%s %s failed (%s %d)", driver, operation, error.status, error.code);
      last_report_ms = now_ms;
      reported_before = reported_this_outage = true;
    }
    fault_active = true;
  }

  void recover(const char* driver) {
    if (!fault_active) return;
    fault_active = false;
    if (reported_this_outage) LOGI("%s recovered", driver);
    reported_this_outage = false;
  }
};
