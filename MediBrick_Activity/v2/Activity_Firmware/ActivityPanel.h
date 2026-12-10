#pragma once

#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <optional>

struct ActivityPanelText
{
    char lines[4][22]{};
    bool batteryLayout = false;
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

    void begin(uint32_t clockHz);
    void beginDisplay(uint32_t clockHz);
    void show(const ActivityPanelText& text);
    void service(uint32_t nowMs, bool pollBattery, bool shortTimeout = false, bool allowDisplayRecovery = true);
    void setDisplayPower(bool on);

    const ActivityBattery& battery() const;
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
    bool sendDisplayBytes(uint8_t control, const uint8_t* bytes, size_t length);
    bool serviceBattery(uint32_t nowMs);
    bool serviceDisplay(uint32_t nowMs, bool allowRecovery);
    void tryDisplay(uint32_t clockHz, uint16_t timeoutMs);

    TwoWire& wire_;
    std::optional<Adafruit_SSD1306> display_;
    ActivityPanelText lastText_{};
    ActivityBattery battery_{};
    ActivityBattery pendingBattery_{};
    bool gaugeFound_ = false;
    bool batteryVoltageRead_ = false;
    bool batteryPollStarted_ = false;
    uint8_t batteryStep_ = 0;
    uint32_t batteryPollMs_ = 0;
    uint32_t batteryErrors_ = 0;

    bool busReady_ = false;
    bool displayWantedOn_ = true;
    uint8_t displayProbeStatus_ = 0;
    uint32_t displayProbeFailures_ = 0;
    bool windowPending_ = false;
    size_t displayOffset_ = 0;
    uint32_t lastDisplayAttemptMs_ = 0;
    uint32_t displayErrors_ = 0;
    uint32_t maxServiceUs_ = 0;
};
