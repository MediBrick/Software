#include "ActivityPanel.h"

#include <cstring>
#include "../ActivityBrickV2Board.h"

namespace {
namespace Panel = ActivityBrickV2::Panel;
constexpr uint32_t kBatteryIntervalMs = 5000;
constexpr uint16_t kTransferTimeoutMs = 2;
constexpr uint32_t kDisplayRetryMs = 1000;
constexpr uint8_t kGaugeRegisters[] = {0x02, 0x04, 0x16}; // VCELL, SOC, CRATE
constexpr uint8_t kGaugeVersion = 0x08;
constexpr uint8_t kDisplayCommands = 0x00;
constexpr uint8_t kDisplayData = 0x40;
constexpr size_t kDisplayChunkBytes = 12;
constexpr size_t kDisplayBytes = Panel::kWidth * (Panel::kHeight / 8);
}

ActivityPanel::ActivityPanel(TwoWire& wire) : wire_(wire)
{
}

void ActivityPanel::begin(uint32_t clockHz)
{
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    uint16_t version = 0;
    gaugeFound_ = readGaugeWord(kGaugeVersion, version) && (version & 0xFFF0) == 0x0010;

    // The display library changes the Wire clock during initialization. Give
    // it the current shared clock for both settings and leave the bus open.
    wire_.beginTransmission(Panel::kOledAddress);
    if (wire_.endTransmission() == 0)
    {
        display_.emplace(Panel::kWidth, Panel::kHeight, &wire_, -1, clockHz, clockHz);
        if (display_->begin(SSD1306_SWITCHCAPVCC, Panel::kOledAddress, false, false))
        {
            displayOn_ = true;
            display_->setRotation(2);
            display_->setTextWrap(false);
            display_->setTextColor(SSD1306_WHITE);
            display_->clearDisplay();
            windowPending_ = true;
        }
        else
        {
            display_.reset();
            ++displayErrors_;
        }
    }
    wire_.setTimeOut(previousTimeout);
}

void ActivityPanel::show(const ActivityPanelText& text)
{
    if (!display_ || std::memcmp(lastText_.lines, text.lines, sizeof(text.lines)) == 0) return;
    lastText_ = text;
    display_->clearDisplay();
    for (uint8_t row = 0; row < 4; ++row)
    {
        display_->setCursor(0, row * 8);
        display_->print(text.lines[row]);
    }
    windowPending_ = true;
    displayOffset_ = 0;
}

void ActivityPanel::service(uint32_t nowMs, bool pollBattery, bool fastBus)
{
    const uint32_t startedUs = micros();
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(fastBus ? 1 : kTransferTimeoutMs);
    const bool worked = (pollBattery && serviceBattery(nowMs)) || serviceDisplay(nowMs);
    wire_.setTimeOut(previousTimeout);
    if (worked)
    {
        const uint32_t elapsed = micros() - startedUs;
        if (elapsed > maxServiceUs_) maxServiceUs_ = elapsed;
    }
}

void ActivityPanel::setDisplayPower(bool on)
{
    if (!display_ || displayOn_ == on) return;
    const uint8_t command = on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    const bool ok = sendDisplayBytes(kDisplayCommands, &command, 1);
    wire_.setTimeOut(previousTimeout);
    if (!ok)
    {
        // A failed command can still have reached the panel. The caller can
        // attempt the opposite command after a cancelled sleep.
        ++displayErrors_;
    }
    displayOn_ = on;
    if (on)
    {
        windowPending_ = true;
        displayOffset_ = 0;
    }
}

const ActivityBattery& ActivityPanel::battery() const { return battery_; }
bool ActivityPanel::hasGauge() const { return gaugeFound_; }
bool ActivityPanel::hasDisplay() const { return display_.has_value(); }
uint32_t ActivityPanel::batteryErrors() const { return batteryErrors_; }
uint32_t ActivityPanel::displayErrors() const { return displayErrors_; }
uint32_t ActivityPanel::maxServiceUs() const { return maxServiceUs_; }

// A single register read with no delay or retry. A missing reply never becomes
// a zero-volt or zero-percent battery reading.
bool ActivityPanel::readGaugeWord(uint8_t reg, uint16_t& word)
{
    wire_.beginTransmission(Panel::kBatteryGaugeAddress);
    wire_.write(reg);
    if (wire_.endTransmission(false) != 0 || wire_.requestFrom(Panel::kBatteryGaugeAddress, 2) != 2) return false;
    const int high = wire_.read();
    const int low = wire_.read();
    if (high < 0 || low < 0) return false;
    word = static_cast<uint16_t>((high << 8) | low);
    return true;
}

bool ActivityPanel::serviceBattery(uint32_t nowMs)
{
    if (!gaugeFound_) return false;
    if (batteryStep_ == 0)
    {
        if (batteryPollStarted_ && nowMs - batteryPollMs_ < kBatteryIntervalMs) return false;
        batteryPollStarted_ = true;
        batteryPollMs_ = nowMs;
    }

    uint16_t word = 0;
    if (!readGaugeWord(kGaugeRegisters[batteryStep_], word))
    {
        ++batteryErrors_;
        battery_.valid = false;
        batteryStep_ = 0;
        return true;
    }
    switch (batteryStep_)
    {
        case 0:
            pendingBattery_.voltage = word * 0.000078125f;
            if (pendingBattery_.voltage < 2.5f || pendingBattery_.voltage > 4.5f)
            {
                battery_.valid = false;
                return true;
            }
            break;
        case 1:
            pendingBattery_.percent = word < 25600 ? word / 256.0f : 100.0f;
            break;
        case 2:
            pendingBattery_.changePerHour = static_cast<int16_t>(word) * 0.208f;
            pendingBattery_.valid = true;
            battery_ = pendingBattery_;
            batteryStep_ = 0;
            return true;
    }
    ++batteryStep_;
    return true;
}

bool ActivityPanel::sendDisplayBytes(uint8_t control, const uint8_t* bytes, size_t length)
{
    wire_.beginTransmission(Panel::kOledAddress);
    const bool controlQueued = wire_.write(control) == 1;
    const bool bytesQueued = wire_.write(bytes, length) == length;
    const uint8_t status = wire_.endTransmission();
    return controlQueued && bytesQueued && status == 0;
}

// Set the address window once per changed frame, then send one short burst per
// service call. The foreground can service sensor interrupts between bursts.
bool ActivityPanel::serviceDisplay(uint32_t nowMs)
{
    if (!displayOn_ || (!windowPending_ && displayOffset_ == kDisplayBytes)) return false;
    if (displayRetry_ && nowMs - displayFailedMs_ < kDisplayRetryMs) return false;
    bool ok;
    if (windowPending_)
    {
        constexpr uint8_t window[] = {
            SSD1306_COLUMNADDR, 0, Panel::kWidth - 1, SSD1306_PAGEADDR, 0, Panel::kHeight / 8 - 1
        };
        ok = sendDisplayBytes(kDisplayCommands, window, sizeof(window));
        windowPending_ = !ok;
    }
    else
    {
        const size_t remaining = kDisplayBytes - displayOffset_;
        const size_t count = remaining < kDisplayChunkBytes ? remaining : kDisplayChunkBytes;
        ok = sendDisplayBytes(kDisplayData, display_->getBuffer() + displayOffset_, count);
        if (ok) displayOffset_ += count;
    }
    displayRetry_ = !ok;
    if (!ok)
    {
        ++displayErrors_;
        displayFailedMs_ = nowMs;
        displayOffset_ = 0;
        windowPending_ = true;
    }
    return true;
}
