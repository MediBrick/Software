#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
using std::min;
template<class T, class U, class V> uint32_t constrain(T v, U lo, V hi) {
  return std::clamp<uint32_t>(v, lo, hi);
}
uint32_t now;
uint32_t millis() { return now; }
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(lock) static_cast<void>(lock)
#define portEXIT_CRITICAL(lock) static_cast<void>(lock)
#define LOGW(...) do {} while (0)
#define LOGE(...) do {} while (0)
#define LOG_LEVEL_WARN 2
#define LOG_LEVEL_ERROR 3
#define LOG_LEVEL_INFO 1
struct CommandReply {
  unsigned level = 0;
  template<class... Args> void diagnostic(unsigned severity, const char *, Args...) { level = severity; }
};

struct ReplyBuffer {
#include "reply_append.inc"
  char buffer[9];
  size_t used = 0;
  bool overflow = false;
};

void checkReplyLineEndings() {
  ReplyBuffer reply;
  const auto append = [&](const char *text) {
    return reply.append(reinterpret_cast<const uint8_t *>(text), std::strlen(text));
  };
  assert(append("a\n") == 2);
  assert(append("b\r") == 2);
  assert(append("\nc\n") == 3);
  assert(std::string(reply.buffer, reply.used) == "a\r\nb\r\nc\r\n");
  assert(append("d") == 0 && reply.overflow);
  reply = {};
  assert(append("12345678\n") == 0 && reply.overflow);
}
#define ARDUINO_USB_CDC_ON_BOOT 1
#ifndef ARDUINO_USB_MODE
#define ARDUINO_USB_MODE 0
#endif
bool USB = false;
constexpr uint32_t kUsbDetachMs = 100, kBleReplyDrainMs = 1000, kBlePeerCloseMs = 1500, kBleStallMs = 5000;
constexpr size_t kCommandBytesPerPass = 64;
struct SerialStub {
  bool host = false, bus = false;
  operator bool() const { return host; }
  bool isPlugged() const { return bus; }
} Serial;
struct Reader { unsigned resets = 0; void reset() { ++resets; } } usbReader, bleReader;
struct Buffer {
  size_t bytes = 0;
  void clear() { bytes = 0; }
  size_t available() const { return bytes; }
} usbOutput, bleOutput, firmwareDiagnostics, bleDiagnostics;
struct Ble {
  bool connected = false, subscribed = false;
  unsigned closes = 0, ends = 0;
  size_t rx = 0, tx = 0;
  uint32_t sent = 0;
  size_t getRxUsed() const { return rx; }
  size_t getTxUsed() const { return tx; }
  int read(uint8_t *, size_t count) { rx -= count; return count; }
  bool discardPendingTx() { tx = 0; return true; }
  bool isConnected() const { return connected; }
  bool isSubscribed() const { return subscribed; }
  bool disconnectClient() { ++closes; return true; }
  uint32_t getBytesTx() const { return sent; }
  uint32_t getWindowBaselineUs() const { return 30000; }
  void end() { ++ends; connected = subscribed = false; }
  int getMode() const { return 3; }
} ble;
struct NimBLEDevice { static bool isInitialized() { return false; } };
enum class CommandSource { Usb, Ble };
struct LinkSettings { char bleName[25] = "test"; int8_t blePower = 127; uint8_t bleMode = 3; bool bleEnabled = true; };
struct Settings { LinkSettings links; } settings;
bool rebootPending = false, sleepPending = false;
unsigned starts = 0;
void startBle(const char *) { ++starts; }
void startConfiguredBle() { ++starts; }
size_t strlcpy(char *dest, const char *src, size_t size) {
  const auto len = std::strlen(src);
  const auto copied = min(len, size - 1);
  std::memcpy(dest, src, copied); dest[copied] = '\0'; return len;
}
constexpr size_t kBleNameMax = 21;
constexpr int8_t kBlePowerAuto = 127;
uint8_t usbStatusTicks = 0, bleStatusTicks = 0;

#include "ble_state.inc"
#include "ble.inc"
#include "usb.inc"

int main() {
  checkReplyLineEndings();
#if ARDUINO_USB_MODE
  Serial.host = Serial.bus = true;
  refreshUsbSession();
  usbOutput.bytes = 30;
  Serial.host = false;
  now = 500; refreshUsbSession();
  assert(usbOutput.bytes == 30 && usbSessionSeen && !usbHostReady);
  Serial.bus = false;
  now = 800; refreshUsbSession();
  now = 899; refreshUsbSession();
  assert(usbOutput.bytes == 30);
  now = 900; refreshUsbSession();
  assert(usbOutput.bytes == 0 && usbQueueResets == 1 && usbReader.resets == 1);

#else
  Serial.host = USB = true;
  refreshUsbSession();
  assert(!usbSessionSeen && usbQueueResets == 0); // Initial event still queued.
  ++usbMountGeneration;
  refreshUsbSession();
  assert(usbSessionSeen && usbQueueResets == 0);
  usbOutput.bytes = 30;
  Serial.host = false; // Terminal close while the device remains mounted.
  now = 500; refreshUsbSession();
  assert(usbOutput.bytes == 30 && usbSessionSeen && !usbHostReady);
  Serial.host = true;
  ++usbMountGeneration; // Physical detach was observable only on re-enumeration.
  now = 600; refreshUsbSession();
  assert(usbOutput.bytes == 0 && usbSessionSeen && usbQueueResets == 1 && usbReader.resets == 1);
  Serial.host = USB = false;
  now = 800; refreshUsbSession();
  now = 899; refreshUsbSession();
  assert(usbSessionSeen && usbQueueResets == 1);
  now = 900; refreshUsbSession();
  assert(!usbSessionSeen && usbQueueResets == 2);
  Serial.host = USB = true;
  ++usbMountGeneration;
  refreshUsbSession();
  assert(usbSessionSeen && usbQueueResets == 2);
#endif

  bleOn = ble.connected = ble.subscribed = true;
  refreshBleSession();
  assert(bleSessionReady());
  bleOutput.bytes = 20; ble.rx = 7; ble.tx = 20; bleSessionWrote = true;
  noteBleSessionChange(false); // an unsubscribe followed by immediate resubscribe
  refreshBleSession();
  assert(ble.closes == 1 && !bleSessionReady() && ble.tx == 0 && ble.rx == 0 && bleOutput.bytes == 0);
  assert(ble.ends == 0);
  ble.connected = ble.subscribed = false;
  noteBleSessionChange(true);
  refreshBleSession();
  ble.connected = ble.subscribed = true;
  noteBleSessionChange(false);
  ble.rx = 3; // first fresh command arrived after the subscribe callback
  refreshBleSession();
  assert(bleSessionReady() && ble.rx == 3);
  ble.tx = 1; // queued reply work, even with telemetry off
  now = 1000; checkBleProgress();
  now = 5999; checkBleProgress();
  assert(ble.closes == 1);
  now = 6000; checkBleProgress();
  assert(ble.closes == 2 && bleStallDisconnects == 1 && ble.ends == 0);

  ble.connected = ble.subscribed = false;
  noteBleSessionChange(true);
  refreshBleSession();
  ble.connected = ble.subscribed = true;
  refreshBleSession();
  rebootPending = true;
  bleOutput.bytes = 10;
  scheduleBleChange(CommandSource::Ble);
  now = 6999; serviceBleChange();
  assert(ble.closes == 2);
  now = 7000; serviceBleChange();
  assert(ble.closes == 3 && ble.ends == 0 && !bleSessionReady());
  now = 8499; serviceBleChange();
  assert(ble.ends == 0);
  now = 8500; serviceBleChange();
  assert(ble.ends == 1 && !bleOn && starts == 0);
}
