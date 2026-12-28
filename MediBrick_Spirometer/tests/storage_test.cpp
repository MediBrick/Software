#include <cassert>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "SpirometerBatteryPolicy.h"

constexpr uint8_t LOG_LEVEL_INFO = 1, LOG_LEVEL_NONE = 5;
struct SpirometerPressure {
  static constexpr uint8_t kDefaultAddress = 0x28;
  static constexpr char kDefaultTransfer = 'A';
  static bool validAddress(uint8_t address) { return address == 0x28 || address == 0x38; }
  static bool validTransfer(char transfer) { return transfer >= 'A' && transfer <= 'D'; }
};
struct SpirometerPanel { static constexpr uint8_t kDefaultContrast = 143; };
struct Print {
  std::string text;
  void println(const char *line) { text.append(line).append("\r\n"); }
  template<class... Args> void printf(const char *format, Args... args) {
    char line[192];
    const int length = std::snprintf(line, sizeof(line), format, args...);
    assert(length >= 0 && static_cast<size_t>(length) < sizeof(line));
    text.append(line, length);
  }
};

struct FakeStore {
  std::map<std::string, std::vector<uint8_t>> keys;
  bool shortWrite = false;
  bool badReadback = false;
  bool failSelection = false;
} store;

struct Preferences {
  bool begin(const char *, bool) { return true; }
  bool isKey(const char *key) { return store.keys.count(key); }
  size_t getBytesLength(const char *key) { return isKey(key) ? store.keys.at(key).size() : 0; }
  size_t getBytes(const char *key, void *dest, size_t size) {
    if (getBytesLength(key) != size) return 0;
    std::memcpy(dest, store.keys.at(key).data(), size);
    if (store.badReadback) {
      static_cast<uint8_t *>(dest)[size - 1] ^= 1;
      store.badReadback = false;
    }
    return size;
  }
  size_t putBytes(const char *key, const void *src, size_t size) {
    const auto *bytes = static_cast<const uint8_t *>(src);
    if (store.shortWrite) --size;
    store.keys[key].assign(bytes, bytes + size);
    return size;
  }
  uint8_t getUChar(const char *key, uint8_t fallback) {
    return getBytesLength(key) == 1 ? store.keys.at(key).front() : fallback;
  }
  size_t putUChar(const char *key, uint8_t value) {
    if (store.failSelection) return 0;
    store.keys[key] = {value};
    return 1;
  }
  bool clear() { store.keys.clear(); return true; }
};

#include "constants.inc"
#include "profile.inc"
Settings settings;
#include "storage.inc"
#include "help.inc"

void testCurrentProfiles() {
  Settings saved;
  assert(readSettings(saved) == SettingsRead::Missing);
  Settings next;
  next.mode = MeasurementMode::Pressure;
  next.oledContrast = 10;
  next.usbDecimation = 4;
  next.bleDecimation = 2;
  next.volumeEnabled = 1;

  store.failSelection = true;
  assert(!saveSettings(next));
  assert(readSettings(saved) == SettingsRead::Missing);
  store.failSelection = false;
  assert(saveSettings(next));
  assert(readSettings(saved) == SettingsRead::Loaded);
  assert(saved.mode == next.mode && saved.oledContrast == 10);
  assert(saved.usbDecimation == 4 && saved.bleDecimation == 2);
  assert(saved.volumeEnabled == 1);

  next.oledContrast = 220;
  next.volumeEnabled = 0;
  store.shortWrite = true;
  assert(!saveSettings(next));
  store.shortWrite = false;
  store.badReadback = true;
  assert(!saveSettings(next));
  store.failSelection = true;
  assert(!saveSettings(next));
  assert(readSettings(saved) == SettingsRead::Loaded && saved.oledContrast == 10 && saved.volumeEnabled == 1);
  store.failSelection = false;
  assert(saveSettings(next));
  assert(readSettings(saved) == SettingsRead::Loaded && saved.oledContrast == 220 && saved.volumeEnabled == 0);
  store.keys[kActiveProfileKey] = {2};
  assert(readSettings(saved) == SettingsRead::Invalid);
  assert(clearSettings());
  assert(readSettings(saved) == SettingsRead::Missing);
}

void testDevelopmentMigration() {
  constexpr size_t sizes[] = {kV1SettingsBytes, kV2SettingsBytes, kV3SettingsBytes,
                              kV4SettingsBytes, kV5SettingsBytes, kV6SettingsBytes};
  for (uint8_t version = 1; version <= 6; ++version) {
    Settings old;
    old.version = version;
    old.links.legacyDecimation = 3;
    old.usbDecimation = 4;
    old.bleDecimation = 2;
    std::strcpy(old.links.bleName, version < 5 ? "LongDevelopmentName12345" : "DevelopmentProfile");
    const auto *bytes = reinterpret_cast<const uint8_t *>(&old);
    store.keys[kLegacySettingsKey].assign(bytes, bytes + sizes[version - 1]);
    Settings migrated;
    assert(readSettings(migrated) == SettingsRead::Loaded);
    assert(migrated.version == kDefaultSettings.version && migrated.oledContrast == 143 && !migrated.volumeEnabled);
    assert(std::strlen(migrated.links.bleName) == (version < 5 ? 21u : 18u));
    assert(migrated.usbDecimation == (version < 4 ? 3 : 4));
    assert(migrated.bleDecimation == (version < 4 ? 3 : 2));
  }
  assert(clearSettings());
}

int main(int argc, char **) {
  testCurrentProfiles();
  if (argc > 1) testDevelopmentMigration();
  Print reply;
  printHelp(reply);
  assert(reply.text.size() <= kReplyBytes);
  assert(reply.text.find("GENERAL COMMANDS") < reply.text.find("PERSISTENCE"));
  assert(reply.text.find("Lir: restart") != std::string::npos);
  const std::string finalLine = std::string("[#] ") + kHelpBorder + "\r\n";
  assert(reply.text.rfind(finalLine) == reply.text.size() - finalLine.size());
}
