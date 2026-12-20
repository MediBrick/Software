#include "ActivityPanel.h"

#include <cstring>
#include "../ActivityBrickV2Board.h"

namespace {
namespace Panel = ActivityBrickV2::Panel;
constexpr uint16_t kTransferTimeoutMs = 2;
constexpr uint16_t kDisplayInitTimeoutMs = 25;
constexpr uint32_t kDisplayRetryMs = 1000;
constexpr uint8_t kGaugeRegisters[] = {0x02, 0x04, 0x16}; // VCELL, SOC, CRATE
constexpr uint8_t kGaugeVersion = 0x08;
constexpr uint8_t kGaugeMode = 0x06;
constexpr uint8_t kGaugeHibernate = 0x0A;
constexpr uint8_t kGaugeConfig = 0x0C;
constexpr uint16_t kGaugeEnableSleep = 0x2000;
constexpr uint16_t kGaugeSleep = 0x0080;
constexpr uint8_t kDisplayCommands = 0x00;
constexpr uint8_t kDisplayNop = 0xE3;
constexpr uint8_t kDisplayData = 0x40;
constexpr size_t kDisplayChunkBytes = 12;
constexpr size_t kDisplayBytes = Panel::kWidth * (Panel::kHeight / 8);
// The 64 x 16 battery outline matches the Stethoscope firmware.
constexpr uint8_t kBatteryBitmap[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1E,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1E,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18,
    0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10,
    0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
}

ActivityPanel::ActivityPanel(TwoWire& wire) : wire_(wire)
{
}

void ActivityPanel::begin(uint32_t clockHz)
{
    beginBattery();
    beginDisplay(clockHz);
}

void ActivityPanel::beginBattery()
{
    busReady_ = true;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    uint16_t version = 0;
    gaugeFound_ = readGaugeWord(kGaugeVersion, version) && (version & 0xFFF0) == 0x0010;
    wire_.setTimeOut(previousTimeout);
    setBatterySleep(false);
}

bool ActivityPanel::readBatteryVoltage(float& voltage)
{
    if (!gaugeFound_ || gaugeWakePending_) return false;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    uint16_t word = 0;
    const bool ok = readGaugeWord(kGaugeRegisters[0], word);
    wire_.setTimeOut(previousTimeout);
    voltage = word * 0.000078125f;
    if (ok && voltage >= 2.5f && voltage <= 4.5f) return true;
    ++batteryErrors_;
    battery_.valid = batteryVoltageRead_ = false;
    batteryStep_ = 0;
    return false;
}

void ActivityPanel::beginDisplay(uint32_t clockHz)
{
    tryDisplay(clockHz, kDisplayInitTimeoutMs);
}

void ActivityPanel::tryDisplay(uint32_t clockHz, uint16_t timeoutMs)
{
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(timeoutMs);
    display_.reset();
    displayPowerPending_ = false;

    // A write of SSD1306 NOP tests the same I2C path as display commands.
    wire_.beginTransmission(Panel::kOledAddress);
    wire_.write(kDisplayCommands);
    wire_.write(kDisplayNop);
    displayProbeStatus_ = wire_.endTransmission();
    if (displayProbeStatus_ == 0)
    {
        // Keep the current shared clock and leave Wire open.
        display_.emplace(Panel::kWidth, Panel::kHeight, &wire_, -1, clockHz, clockHz);
        if (display_->begin(SSD1306_SWITCHCAPVCC, Panel::kOledAddress, false, false))
        {
            display_->setRotation(2);
            display_->setTextWrap(false);
            display_->setTextColor(SSD1306_WHITE);
            display_->clearDisplay();
            contrastPending_ = contrast_ != kDefaultContrast;
            lastText_ = {};
            windowPending_ = true;
            displayOffset_ = 0;
        }
        else
        {
            display_.reset();
            ++displayErrors_;
        }
    }
    else
    {
        ++displayProbeFailures_;
    }
    wire_.setTimeOut(previousTimeout);
    lastDisplayAttemptMs_ = millis();
}

void ActivityPanel::show(const ActivityPanelText& text)
{
    if (!display_) return;
    if (lastText_.layout == text.layout &&
        lastText_.batteryPercent == text.batteryPercent &&
        lastText_.chargeBarPixels == text.chargeBarPixels &&
        std::memcmp(lastText_.lines, text.lines, sizeof(text.lines)) == 0) return;
    lastText_ = text;
    display_->clearDisplay();
    if (text.layout == ActivityPanelText::Layout::Battery)
    {
        display_->drawBitmap(0, 16, kBatteryBitmap, 64, 16, SSD1306_WHITE);
        const int fill = (55 * text.batteryPercent + 50) / 100;
        if (fill > 0) display_->fillRect(3, 19, fill, 10, SSD1306_WHITE);
        display_->drawRect(1, 1, 32, 14, SSD1306_WHITE);
        display_->drawRect(34, 1, 32, 14, SSD1306_WHITE);
        const int rate = text.chargeBarPixels;
        if (rate < 0) display_->fillRect(33 + rate, 3, -rate, 10, SSD1306_WHITE);
        if (rate > 0) display_->fillRect(35, 3, rate, 10, SSD1306_WHITE);
        display_->setCursor(68, 4);
        display_->print(text.lines[0]);
        display_->setCursor(68, 20);
        display_->print(text.lines[1]);
    }
    else if (text.layout == ActivityPanelText::Layout::Clock)
    {
        if (text.lines[1][0] == '\0')
        {
            const int messageWidth = std::strlen(text.lines[0]) * 6;
            display_->setCursor((Panel::kWidth - messageWidth) / 2, (Panel::kHeight - 8) / 2);
            display_->print(text.lines[0]);
        }
        else
        {
            const int timeWidth = std::strlen(text.lines[0]) * 12;
            const int dateWidth = std::strlen(text.lines[1]) * 6;
            display_->setTextSize(2);
            display_->setCursor((Panel::kWidth - timeWidth) / 2, 0);
            display_->print(text.lines[0]);
            display_->setTextSize(1, 2);
            // Use the two blank pixels below the double-height date glyphs.
            display_->setCursor((Panel::kWidth - dateWidth) / 2, Panel::kHeight / 2 + 2);
            display_->print(text.lines[1]);
            display_->setTextSize(1);
        }
    }
    else
    {
        for (uint8_t row = 0; row < 4; ++row)
        {
            display_->setCursor(0, row * 8);
            display_->print(text.lines[row]);
        }
    }
    windowPending_ = true;
    displayOffset_ = 0;
}

void ActivityPanel::service(uint32_t nowMs, bool pollBattery, bool shortTimeout,
                            bool allowDisplayRecovery, bool serviceOled)
{
    if (!busReady_) return;
    const uint32_t startedUs = micros();
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(shortTimeout ? 1 : kTransferTimeoutMs);
    const bool worked = (pollBattery && serviceBattery(nowMs)) ||
                        (serviceOled && serviceDisplay(nowMs, allowDisplayRecovery));
    wire_.setTimeOut(previousTimeout);
    if (worked)
    {
        const uint32_t elapsed = micros() - startedUs;
        if (elapsed > maxServiceUs_) maxServiceUs_ = elapsed;
    }
}

void ActivityPanel::requestDisplayPower(bool on)
{
    if (displayWantedOn_ == on) return;
    displayWantedOn_ = on;
    displayPowerPending_ = hasDisplay();
}

void ActivityPanel::setDisplayPower(bool on)
{
    requestDisplayPower(on);
    if (!displayPowerPending_) return;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    applyDisplayPower(millis());
    wire_.setTimeOut(previousTimeout);
}

void ActivityPanel::applyDisplayPower(uint32_t nowMs)
{
    displayPowerPending_ = false;
    const uint8_t command = displayWantedOn_ ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF;
    if (!sendDisplayBytes(kDisplayCommands, &command, 1))
    {
        ++displayErrors_;
        display_.reset();
        lastDisplayAttemptMs_ = nowMs;
        return;
    }
    if (displayWantedOn_)
    {
        windowPending_ = true;
        displayOffset_ = 0;
    }
}

void ActivityPanel::setContrast(uint8_t contrast)
{
    if (contrast == contrast_) return;
    contrast_ = contrast;
    contrastPending_ = true;
}

bool ActivityPanel::contrastApplied() const { return display_ && !contrastPending_; }

const ActivityBattery& ActivityPanel::battery() const { return battery_; }
bool ActivityPanel::latestBatteryVoltage(float& voltage) const
{
    if (!batteryVoltageRead_) return false;
    voltage = pendingBattery_.voltage;
    return true;
}

bool ActivityPanel::hasGauge() const { return gaugeFound_; }
bool ActivityPanel::hasDisplay() const { return display_.has_value(); }
uint8_t ActivityPanel::displayProbeStatus() const { return displayProbeStatus_; }
uint32_t ActivityPanel::displayProbeFailures() const { return displayProbeFailures_; }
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

bool ActivityPanel::writeGaugeWord(uint8_t reg, uint16_t word)
{
    const uint8_t bytes[] = {reg, static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word)};
    wire_.beginTransmission(Panel::kBatteryGaugeAddress);
    const size_t written = wire_.write(bytes, sizeof(bytes));
    return wire_.endTransmission() == 0 && written == sizeof(bytes);
}

bool ActivityPanel::setBatterySleep(bool sleep)
{
    if (!gaugeFound_) return true;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    uint16_t config = 0;
    bool ok = readGaugeWord(kGaugeConfig, config);
    if (ok && sleep)
    {
        ok = writeGaugeWord(kGaugeMode, kGaugeEnableSleep) &&
             writeGaugeWord(kGaugeConfig, config | kGaugeSleep);
    }
    else if (ok)
    {
        ok = ((config & kGaugeSleep) == 0 || writeGaugeWord(kGaugeConfig, config & ~kGaugeSleep)) &&
             writeGaugeWord(kGaugeMode, 0) && writeGaugeWord(kGaugeHibernate, 0);
    }
    if (ok)
        ok = readGaugeWord(kGaugeConfig, config) && ((config & kGaugeSleep) != 0) == sleep;
    wire_.setTimeOut(previousTimeout);
    gaugeWakePending_ = !sleep && !ok;
    battery_.valid = false;
    batteryVoltageRead_ = false;
    batteryStep_ = 0;
    if (!ok) ++batteryErrors_;
    return ok;
}

bool ActivityPanel::serviceBattery(uint32_t nowMs)
{
    if (!gaugeFound_) return false;
    if (batteryStep_ == 0)
    {
        if (batteryPollStarted_ && nowMs - batteryPollMs_ < kBatteryIntervalMs) return false;
        batteryPollStarted_ = true;
        batteryPollMs_ = nowMs;
        if (gaugeWakePending_ && !setBatterySleep(false)) return true;
    }

    uint16_t word = 0;
    if (!readGaugeWord(kGaugeRegisters[batteryStep_], word))
    {
        ++batteryErrors_;
        batteryVoltageRead_ = false;
        battery_.valid = false;
        batteryStep_ = 0;
        return true;
    }
    switch (batteryStep_)
    {
        case 0:
            pendingBattery_.voltage = word * 0.000078125f;
            batteryVoltageRead_ = true;
            if (pendingBattery_.voltage < 2.5f || pendingBattery_.voltage > 4.5f)
            {
                ++batteryErrors_;
                battery_.valid = batteryVoltageRead_ = false;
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
            batterySampleMs_ = batteryPollMs_;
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
bool ActivityPanel::serviceDisplay(uint32_t nowMs, bool allowRecovery)
{
    if (displayPowerPending_)
    {
        applyDisplayPower(nowMs);
        return true;
    }
    if (!displayWantedOn_) return false;
    if (!display_)
    {
        if (!allowRecovery || nowMs - lastDisplayAttemptMs_ < kDisplayRetryMs) return false;
        // A missing OLED costs one short probe. Reinitialize only after an ACK.
        tryDisplay(wire_.getClock(), wire_.getTimeOut());
        return true;
    }
    bool ok;
    if (contrastPending_)
    {
        const uint8_t contrast[] = {SSD1306_SETCONTRAST, contrast_};
        ok = sendDisplayBytes(kDisplayCommands, contrast, sizeof(contrast));
        contrastPending_ = !ok;
    }
    else if (windowPending_)
    {
        constexpr uint8_t window[] = {
            SSD1306_COLUMNADDR, 0, Panel::kWidth - 1, SSD1306_PAGEADDR, 0, Panel::kHeight / 8 - 1
        };
        ok = sendDisplayBytes(kDisplayCommands, window, sizeof(window));
        windowPending_ = !ok;
    }
    else if (displayOffset_ < kDisplayBytes)
    {
        const size_t remaining = kDisplayBytes - displayOffset_;
        const size_t count = remaining < kDisplayChunkBytes ? remaining : kDisplayChunkBytes;
        ok = sendDisplayBytes(kDisplayData, display_->getBuffer() + displayOffset_, count);
        if (ok) displayOffset_ += count;
    }
    else return false;
    if (!ok)
    {
        ++displayErrors_;
        display_.reset();
        lastDisplayAttemptMs_ = nowMs;
    }
    return true;
}
