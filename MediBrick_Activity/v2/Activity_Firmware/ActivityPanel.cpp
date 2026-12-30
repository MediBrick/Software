#include "ActivityPanel.h"
#include "../../../Common/PanelPages.h"

#include <cstdlib>
#include <cstring>
#include "../ActivityBrickV2Board.h"

namespace {
namespace Panel = ActivityBrickV2::Panel;
constexpr uint16_t kTransferTimeoutMs = 2;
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
constexpr size_t kDisplayChunkBytes = 12;
constexpr size_t kDisplayBytes = Panel::kWidth * (Panel::kHeight / 8);
// The 64 x 16 battery outline matches the Stethoscope firmware.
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
    const bool versionRead = readGaugeWord(kGaugeVersion, version);
    gaugeFound_ = versionRead && (version & 0xFFF0) == 0x0010;
    if (!gaugeFound_) {
        if (versionRead) gaugeFailure_ = {"MAX17048 version mismatch", version};
        ++batteryErrors_;
    }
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
    if (ok) gaugeFailure_ = {"gauge voltage outside range (raw)", word};
    ++batteryErrors_;
    battery_.valid = batteryVoltageRead_ = false;
    batteryStep_ = 0;
    return false;
}

ActivityPanel::DisplayBuffer::DisplayBuffer(TwoWire& wire)
    : Adafruit_SSD1306(Panel::kWidth, Panel::kHeight, &wire, -1)
{
    buffer = static_cast<uint8_t*>(calloc(kDisplayBytes, 1));
    setRotation(2);
    setTextWrap(false);
    setTextColor(SSD1306_WHITE);
}

void ActivityPanel::resetBusState()
{
    frameTransfer_.invalidate();
    display_.reset();
    displayPowerPending_ = false;
    displayDetected_ = false;
    busReady_ = false;
    gaugeFound_ = false;
    battery_.valid = batteryVoltageRead_ = false;
    batteryStep_ = 0;
    batteryPollStarted_ = false;
}

void ActivityPanel::beginDisplay(uint32_t)
{
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    tryDisplay(millis());
    wire_.setTimeOut(previousTimeout);
}

void ActivityPanel::tryDisplay(uint32_t nowMs)
{
    lastDisplayAttemptMs_ = nowMs;
    const uint8_t probe = kDisplayNop;
    if (!sendDisplayBytes(kDisplayCommands, &probe, sizeof(probe)))
    {
        displayProbeStatus_ = displayFailure_.detail;
        ++displayProbeFailures_;
        return;
    }
    displayProbeStatus_ = 0;
    displayDetected_ = true;
    display_.emplace(wire_);
    if (!display_->getBuffer())
    {
        display_.reset();
        displayFailure_ = {"allocate frame buffer", 0};
        ++displayErrors_;
        return;
    }
    displayInitStep_ = 0;
}

void ActivityPanel::initializeDisplayStep()
{
    // 128x32 internal charge-pump panel. Each step is one bounded bus write.
    static constexpr uint8_t timing[] = {0xAE, 0xD5, 0x80, 0xA8, Panel::kHeight - 1,
                                         0xD3, 0x00, 0x40};
    static constexpr uint8_t geometry[] = {0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x02,
                                           0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E};
    bool ok;
    if (displayInitStep_ == 0) ok = sendDisplayBytes(kDisplayCommands, timing, sizeof(timing));
    else if (displayInitStep_ == 1) ok = sendDisplayBytes(kDisplayCommands, geometry, sizeof(geometry));
    else ok = writeDisplayPower(displayWantedOn_);
    if (!ok)
    {
        ++displayErrors_;
        display_.reset();
        lastDisplayAttemptMs_ = millis();
        return;
    }
    if (++displayInitStep_ == kDisplayInitSteps)
    {
        displayPowerPending_ = false;
        contrastPending_ = true;
        lastText_ = {};
        frameTransfer_.invalidate();
        frameTransfer_.queue();
    }
}

void ActivityPanel::show(const ActivityPanelText& text)
{
    if (!hasDisplay()) return;
    if (lastText_.layout == text.layout &&
        lastText_.batteryFill == text.batteryFill &&
        lastText_.chargeBarPixels == text.chargeBarPixels &&
        std::memcmp(lastText_.lines, text.lines, sizeof(text.lines)) == 0) return;
    lastText_ = text;
    display_->clearDisplay();
    if (text.layout == ActivityPanelText::Layout::Battery)
    {
        MediBrickPanel::drawBatteryBars(*display_, text.batteryFill, text.chargeBarPixels);
        for (uint8_t row = 0; row < 4; ++row)
        {
            display_->setCursor(68, row * 8);
            display_->print(text.lines[row]);
        }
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
    frameTransfer_.queue();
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

bool ActivityPanel::writeDisplayPower(bool on)
{
    const uint8_t enable[] = {0x8D, 0x14, SSD1306_DISPLAYON};
    const uint8_t disable[] = {SSD1306_DISPLAYOFF, 0x8D, 0x10};
    const bool ok = sendDisplayBytes(kDisplayCommands, on ? enable : disable, sizeof(enable));
    if (!ok) displayFailure_.operation = on ? "enable OLED charge pump" : "disable OLED charge pump";
    return ok;
}

bool ActivityPanel::prepareDisplaySleep()
{
    displayPowerPending_ = false;
    frameTransfer_.invalidate();
    if (!displayDetected_) return true;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    const bool ok = writeDisplayPower(false);
    wire_.setTimeOut(previousTimeout);
    if (!ok) ++displayErrors_;
    // Force initialization if sleep is canceled, without changing the session preference.
    display_.reset();
    lastDisplayAttemptMs_ = millis();
    return ok;
}

void ActivityPanel::applyDisplayPower(uint32_t nowMs)
{
    displayPowerPending_ = false;
    if (!writeDisplayPower(displayWantedOn_))
    {
        ++displayErrors_;
        display_.reset();
        lastDisplayAttemptMs_ = nowMs;
        return;
    }
    if (displayWantedOn_)
    {
        frameTransfer_.queue();
    }
}

void ActivityPanel::setContrast(uint8_t contrast)
{
    if (contrast == contrast_) return;
    contrast_ = contrast;
    contrastPending_ = true;
}

bool ActivityPanel::contrastApplied() const { return hasDisplay() && !contrastPending_; }

const ActivityBattery& ActivityPanel::battery() const { return battery_; }
bool ActivityPanel::latestBatteryVoltage(float& voltage) const
{
    if (!batteryVoltageRead_) return false;
    voltage = pendingBattery_.voltage;
    return true;
}

bool ActivityPanel::hasGauge() const { return gaugeFound_; }
bool ActivityPanel::hasDisplay() const { return display_ && !displayInitializing(); }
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
    const int status = wire_.endTransmission(false);
    if (status != 0) {
        gaugeFailure_ = {"gauge register select (Wire status)", status};
        return false;
    }
    const int received = wire_.requestFrom(Panel::kBatteryGaugeAddress, 2);
    if (received != 2) {
        gaugeFailure_ = {"gauge short read (bytes)", received};
        return false;
    }
    const int high = wire_.read();
    const int low = wire_.read();
    if (high < 0 || low < 0) {
        gaugeFailure_ = {"gauge short read (bytes)", high < 0 ? 0 : 1};
        return false;
    }
    word = static_cast<uint16_t>((high << 8) | low);
    return true;
}

bool ActivityPanel::writeGaugeWord(uint8_t reg, uint16_t word)
{
    const uint8_t bytes[] = {reg, static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word)};
    wire_.beginTransmission(Panel::kBatteryGaugeAddress);
    const size_t written = wire_.write(bytes, sizeof(bytes));
    const int status = wire_.endTransmission();
    if (status != 0) gaugeFailure_ = {"gauge register write (Wire status)", status};
    else if (written != sizeof(bytes)) gaugeFailure_ = {"gauge short write (bytes)", static_cast<int>(written)};
    return status == 0 && written == sizeof(bytes);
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
    if (ok && readGaugeWord(kGaugeConfig, config))
    {
        ok = ((config & kGaugeSleep) != 0) == sleep;
        if (!ok) gaugeFailure_ = {"verify gauge sleep bit", config};
    }
    else ok = false;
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
                gaugeFailure_ = {"gauge voltage outside range (raw)", word};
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
    const size_t written = wire_.write(bytes, length);
    const uint8_t status = wire_.endTransmission();
    if (status != 0) displayFailure_ = {"OLED transfer (Wire status)", status};
    else if (!controlQueued || written != length) displayFailure_ = {"OLED short write (bytes)", static_cast<int>(written)};
    return controlQueued && written == length && status == 0;
}

// The foreground can service sensor interrupts between OLED transactions.
bool ActivityPanel::serviceDisplay(uint32_t nowMs, bool allowRecovery)
{
    if (displayInitializing())
    {
        initializeDisplayStep();
        return true;
    }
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
        tryDisplay(nowMs);
        return true;
    }
    bool ok;
    if (contrastPending_)
    {
        const uint8_t contrast[] = {SSD1306_SETCONTRAST, contrast_};
        ok = sendDisplayBytes(kDisplayCommands, contrast, sizeof(contrast));
        contrastPending_ = !ok;
    }
    else
    {
        using Step = MediBrickPanel::OledFrameTransfer::Step;
        const auto step = frameTransfer_.service(display_->getBuffer(), kDisplayChunkBytes,
            [this](uint8_t control, const uint8_t* bytes, size_t count) {
                return sendDisplayBytes(control, bytes, count);
            });
        if (step == Step::Idle) return false;
        ok = step == Step::Sent;
    }
    if (!ok)
    {
        ++displayErrors_;
        display_.reset();
        lastDisplayAttemptMs_ = nowMs;
    }
    return true;
}
