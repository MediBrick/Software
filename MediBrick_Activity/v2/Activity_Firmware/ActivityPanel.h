#pragma once

#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <optional>

struct ActivityPanelText
{
    enum class Layout { Text, Battery, Clock };

    char lines[4][22]{};
    Layout layout = Layout::Text;
    uint8_t batteryPercent = 0;
    int8_t chargeBarPixels = 0;
};

struct ActivityBattery
{
    float voltage = 0;
    float percent = 0;
    float changePerHour = 0;
    bool valid = false;
};

// Operates on the shared Wire bus from the firmware foreground only.
class ActivityPanel
{
public:
    explicit ActivityPanel(TwoWire& wire);

    static constexpr uint32_t kStandardServiceBudgetUs = 2500;
    static constexpr uint32_t kFastServiceBudgetUs = 1500;
    static constexpr uint32_t kBatteryIntervalMs = 5000;
    static constexpr uint8_t kDefaultContrast = 0x8F; // Adafruit SSD1306 default for 128x32.

    void begin(uint32_t clockHz);
    void beginBattery();
    bool readBatteryVoltage(float& voltage);
    void beginDisplay(uint32_t clockHz);
    void show(const ActivityPanelText& text);
    void service(uint32_t nowMs, bool pollBattery, bool shortTimeout = false,
                 bool allowDisplayRecovery = true, bool serviceOled = true);
    void requestDisplayPower(bool on);
    void setDisplayPower(bool on);
    bool setBatterySleep(bool sleep);
    void setContrast(uint8_t contrast);
    bool contrastApplied() const;

    const ActivityBattery& battery() const;
    uint32_t batterySampleMs() const { return batterySampleMs_; }
    bool latestBatteryVoltage(float& voltage) const;
    bool hasGauge() const;
    bool hasDisplay() const;
    uint8_t displayProbeStatus() const;
    uint32_t displayProbeFailures() const;
    uint32_t batteryErrors() const;
    uint32_t displayErrors() const;
    uint32_t maxServiceUs() const;

private:
    bool readGaugeWord(uint8_t reg, uint16_t& word);
    bool writeGaugeWord(uint8_t reg, uint16_t word);
    bool sendDisplayBytes(uint8_t control, const uint8_t* bytes, size_t length);
    bool serviceBattery(uint32_t nowMs);
    bool serviceDisplay(uint32_t nowMs, bool allowRecovery);
    void applyDisplayPower(uint32_t nowMs);
    void tryDisplay(uint32_t clockHz, uint16_t timeoutMs);

    TwoWire& wire_;
    std::optional<Adafruit_SSD1306> display_;
    ActivityPanelText lastText_{};
    ActivityBattery battery_{};
    ActivityBattery pendingBattery_{};
    bool gaugeFound_ = false;
    bool gaugeWakePending_ = false;
    bool batteryVoltageRead_ = false;
    bool batteryPollStarted_ = false;
    uint8_t batteryStep_ = 0;
    uint32_t batteryPollMs_ = 0;
    uint32_t batterySampleMs_ = 0;
    uint32_t batteryErrors_ = 0;

    bool busReady_ = false;
    bool displayWantedOn_ = true;
    bool displayPowerPending_ = false;
    uint8_t contrast_ = kDefaultContrast;
    bool contrastPending_ = false;
    uint8_t displayProbeStatus_ = 0;
    uint32_t displayProbeFailures_ = 0;
    bool windowPending_ = false;
    size_t displayOffset_ = 0;
    uint32_t lastDisplayAttemptMs_ = 0;
    uint32_t displayErrors_ = 0;
    uint32_t maxServiceUs_ = 0;
};
