// OLED and battery service adapted from Activity v2 ActivityPanel.
#pragma once

#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <optional>
#include "../../Common/OledFrameTransfer.h"

struct SpirometerPanelFrame
{
    char lines[4][22]{};
    int batteryFill = -1; // Negative for text-only frames.
    int rateFill = 0;     // Negative for discharge, positive for charge.
};

struct SpirometerBattery
{
    float voltage = 0;
    float percent = 0;
    float changePerHour = 0;
    uint32_t updatedMs = 0;
    bool valid = false;
};

struct SpirometerPanelTiming
{
    uint32_t attempts = 0;
    uint64_t totalUs = 0;
    uint32_t maxUs = 0;
};

// Operates on the shared Wire bus from the firmware foreground only.
class SpirometerPanel
{
public:
    static constexpr uint8_t kDefaultContrast = 0x8f;

    explicit SpirometerPanel(TwoWire& wire);

    void begin(uint32_t clockHz);
    void invalidateBus();
    void show(const SpirometerPanelFrame& frame);
    void showBattery();
    void service(uint32_t nowMs, bool fastBus, bool volumeCaptureActive = false);
    bool setDisplayPower(bool on);
    bool setContrast(uint8_t contrast);
    bool prepareDisplaySleep();
    bool readGaugeHibernateConfig(uint16_t& config);

    const SpirometerBattery& battery() const;
    bool hasGauge() const;
    bool hasDisplay() const;
    bool displayRequested() const { return displayRequested_; }
    bool displayOn() const { return displayOn_; }
    bool displayPowerKnown() const { return displayPowerKnown_; }
    uint32_t batteryErrors() const;
    uint32_t displayErrors() const;
    uint32_t displayFrameBytes() const { return frameTransfer_.transferredBytes(); }
    int8_t lastGaugeError() const;
    int8_t lastDisplayError() const;
    uint32_t gaugeSetupFailures() const { return gaugeSetupFailures_; }
    uint32_t displaySetupFailures() const { return displaySetupFailures_; }
    int8_t lastGaugeSetupError() const { return lastGaugeSetupError_; }
    int8_t lastDisplaySetupError() const { return lastDisplaySetupError_; }
    const SpirometerPanelTiming& gaugeTiming() const { return gaugeTiming_; }
    const SpirometerPanelTiming& displayTiming() const { return displayTiming_; }

private:
    bool readGaugeWord(uint8_t reg, uint16_t& word);
    bool writeGaugeWord(uint8_t reg, uint16_t word);
    bool wakeGauge();
    bool sendDisplayBytes(uint8_t control, const uint8_t* bytes, size_t length);
    bool serviceBattery(uint32_t nowMs);
    bool serviceDisplay(uint32_t nowMs, size_t chunkBytes);

    TwoWire& wire_;
    std::optional<Adafruit_SSD1306> display_;
    SpirometerPanelFrame lastFrame_{};
    SpirometerBattery battery_{};
    SpirometerBattery pendingBattery_{};
    bool gaugeFound_ = false;
    bool batteryPollStarted_ = false;
    uint8_t batteryStep_ = 0;
    uint32_t batteryPollMs_ = 0;
    uint32_t gaugeWokeMs_ = 0;
    bool gaugeSettling_ = false;
    uint32_t batteryErrors_ = 0;
    int8_t lastGaugeError_ = 0;
    uint32_t gaugeSetupFailures_ = 0;
    int8_t lastGaugeSetupError_ = 0;

    bool displayRequested_ = true;
    uint8_t contrast_ = kDefaultContrast;
    bool displayOn_ = false;
    bool displayPowerKnown_ = false;
    MediBrickPanel::OledFrameTransfer frameTransfer_;
    bool displayRetry_ = false;
    uint32_t displayFailedMs_ = 0;
    uint32_t displayErrors_ = 0;
    int8_t lastDisplayError_ = 0;
    uint32_t displaySetupFailures_ = 0;
    int8_t lastDisplaySetupError_ = 0;
    SpirometerPanelTiming gaugeTiming_{};
    SpirometerPanelTiming displayTiming_{};
};
