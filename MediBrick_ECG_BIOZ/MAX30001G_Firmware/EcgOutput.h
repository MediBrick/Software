#pragma once

#include <Arduino.h>
#include <RingBuffer.h>

constexpr size_t kReplyCapacity = 8192;
constexpr size_t kTelemetryBacklog = 4096;
constexpr size_t kDiagnosticBacklog = 1024;
static_assert(kReplyCapacity + kTelemetryBacklog <= 16384);

struct Settings;
struct ProfileRecord;
enum class ProfileState;
enum class LifecycleAction : uint8_t;
enum class CommandSource : uint8_t;

// A single FIFO preserves the order of a partly submitted record and later
// replies. Admission limits reserve space before each complete enqueue.
struct LinkOutput {
  RingBuffer<char, 16384> queue;
  uint32_t accepted = 0;
  uint32_t recordsDropped = 0;
  uint32_t repliesDropped = 0;
  uint32_t diagnosticsDropped = 0;
  uint32_t resets = 0;
  uint32_t spectraLost = 0;
  uint32_t spectrumEnd = 0;
  uint32_t spectrumNotificationEnd = 0;
  bool spectrumPending = false;
  bool spectrumInLibrary = false;
  uint8_t decimation = 1;
  uint8_t phase = 0;
  uint32_t throughput = 0;

  bool eligible() {
    if (phase++ != 0) {
      if (phase >= decimation) phase = 0;
      return false;
    }
    if (phase >= decimation) phase = 0;
    return true;
  }

  size_t availableRoom() const { return queue.capacity() - queue.available(); }

  bool add(const char* data, size_t length, size_t backlog) {
    if (queue.available() + length > backlog || length > availableRoom()) return false;
    return queue.push(data, length) == length;
  }

  void retire(size_t sent) {
    queue.consume(sent);
    accepted += sent;
    if (spectrumPending && static_cast<int32_t>(accepted - spectrumEnd) >= 0) spectrumPending = false;
  }

  void reset() {
    if (spectrumPending || spectrumInLibrary) ++spectraLost;
    spectrumInLibrary = false;
    spectrumPending = false;
    queue.clear();
    phase = 0;
    ++resets;
  }
};

// Normalizes line endings across Print calls. The command path enqueues the
// entire reply only if formatting fits.
class ReplyText : public Print {
public:
  void reset(const char* prefix) {
    length = 0;
    overflow = false;
    atStart = true;
    previousCR = false;
    prefix_ = prefix;
  }

  size_t write(uint8_t byte) override {
    if (atStart && prefix_) {
      for (const char* p = prefix_; *p; ++p) append(*p);
    }
    if (byte == '\n' && !previousCR) append('\r');
    append(byte);
    previousCR = byte == '\r';
    atStart = byte == '\n';
    return 1;
  }

  void setPrefix(const char* prefix) { prefix_ = prefix; }

  void finish() {
    if (!atStart) write('\n');
  }

  char bytes[kReplyCapacity]{};
  size_t length = 0;
  bool overflow = false;

private:
  void append(char c) {
    if (length == sizeof(bytes)) overflow = true;
    else bytes[length++] = c;
  }

  const char* prefix_ = nullptr;
  bool atStart = true;
  bool previousCR = false;
};

class UsbDiagnostics : public Print {
public:
  explicit UsbDiagnostics(LinkOutput& link) : link_(link) {}

  size_t write(uint8_t byte) override {
    if (byte == '\n' && !previousCR_) append('\r');
    append(byte);
    previousCR_ = byte == '\r';
    if (byte == '\n') {
      if (overflow_ || !link_.add(line_, length_, kDiagnosticBacklog)) ++link_.diagnosticsDropped;
      reset();
    }
    return 1;
  }

  void reset() {
    length_ = 0;
    overflow_ = false;
    previousCR_ = false;
  }

private:
  void append(char byte) {
    if (length_ == sizeof(line_)) overflow_ = true;
    else line_[length_++] = byte;
  }

  LinkOutput& link_;
  char line_[512]{};
  size_t length_ = 0;
  bool overflow_ = false;
  bool previousCR_ = false;
};

class DisabledDiagnostics : public Print {
public:
  size_t write(uint8_t) override { return 1; }
};
