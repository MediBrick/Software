// OLED and battery service adapted from Activity v2 ActivityPanel.
#include "SpirometerPanel.h"
#include "../../Common/PanelPages.h"

#include <algorithm>
#include <cstring>

namespace {
constexpr uint8_t kOledAddress = 0x3C;
constexpr uint8_t kBatteryGaugeAddress = 0x36;
constexpr uint8_t kWidth = 128;
constexpr uint8_t kHeight = 32;
constexpr uint32_t kBatteryIntervalMs = 5000;
constexpr uint32_t kBatteryFreshMs = 2 * kBatteryIntervalMs;
constexpr uint32_t kGaugeWakeSettleMs = 1100;
constexpr uint16_t kTransferTimeoutMs = 2;
constexpr uint32_t kDisplayRetryMs = 1000;
constexpr uint8_t kGaugeRegisters[] = {0x02, 0x04, 0x16}; // VCELL, SOC, CRATE
constexpr uint8_t kGaugeVersion = 0x08;
constexpr uint8_t kGaugeMode = 0x06;
constexpr uint8_t kGaugeHibernate = 0x0a;
constexpr uint8_t kGaugeConfig = 0x0c;
constexpr uint16_t kGaugeSleepBit = 0x0080;
constexpr uint8_t kDisplayCommands = 0x00;
constexpr size_t kDisplayChunkBytes = 12;
constexpr size_t kCaptureDisplayChunkBytes = 6;
}

SpirometerPanel::SpirometerPanel(TwoWire& wire) : wire_(wire)
{
}

void SpirometerPanel::begin(uint32_t clockHz)
{
    invalidateBus();
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    uint16_t version = 0;
    if (readGaugeWord(kGaugeVersion, version))
    {
        if ((version & 0xFFF0) == 0x0010) gaugeFound_ = wakeGauge();
        else lastGaugeError_ = -2;
    }
    if (!gaugeFound_)
    {
        ++gaugeSetupFailures_;
        lastGaugeSetupError_ = lastGaugeError_;
    }

    // The display library changes the Wire clock during initialization. Give
    // it the current shared clock for both settings and leave the bus open.
    wire_.beginTransmission(kOledAddress);
    const uint8_t status = wire_.endTransmission();
    if (status == 0)
    {
        display_.emplace(kWidth, kHeight, &wire_, -1, clockHz, clockHz);
        if (display_->begin(SSD1306_SWITCHCAPVCC, kOledAddress, false, false))
        {
            display_->setTextWrap(false);
            display_->setTextColor(SSD1306_WHITE);
            display_->clearDisplay();
            if (!setDisplayPower(displayRequested_)) display_.reset();
        }
        else
        {
            display_.reset();
            ++displayErrors_;
            lastDisplayError_ = -2;
        }
    }
    else lastDisplayError_ = status;
    if (!display_)
    {
        ++displaySetupFailures_;
        lastDisplaySetupError_ = lastDisplayError_;
    }
    wire_.setTimeOut(previousTimeout);
}

void SpirometerPanel::invalidateBus()
{
    gaugeFound_ = false;
    battery_ = {};
    pendingBattery_ = {};
    batteryPollStarted_ = false;
    batteryStep_ = 0;
    gaugeSettling_ = false;
    display_.reset();
    displayOn_ = false;
    displayPowerKnown_ = false;
    frameTransfer_.invalidate();
    displayRetry_ = false;
    lastFrame_ = {};
}

void SpirometerPanel::show(const SpirometerPanelFrame& frame)
{
    if (!display_ || (lastFrame_.batteryFill == frame.batteryFill &&
                     lastFrame_.rateFill == frame.rateFill &&
                     std::memcmp(lastFrame_.lines, frame.lines, sizeof(frame.lines)) == 0)) return;
    lastFrame_ = frame;
    display_->clearDisplay();
    const bool batteryGraphics = frame.batteryFill >= 0;
    if (batteryGraphics) MediBrickPanel::drawBatteryBars(*display_, frame.batteryFill, frame.rateFill);
    for (uint8_t row = 0; row < 4; ++row)
    {
        display_->setCursor(batteryGraphics ? 68 : 0, row * 8);
        display_->print(frame.lines[row]);
    }
    frameTransfer_.queue();
}

void SpirometerPanel::showBattery()
{
    if (!display_) return;
    SpirometerPanelFrame frame{};
    const char* unavailable = battery_.valid ? nullptr : !gaugeFound_ ? "Gauge unavailable" :
                              battery_.updatedMs ? "Battery stale" : "No valid reading";
    const auto batteryPage = MediBrickPanel::batteryPage(
        battery_.percent, battery_.voltage, battery_.changePerHour, unavailable);
    std::memcpy(frame.lines, batteryPage.lines, sizeof frame.lines);
    frame.batteryFill = batteryPage.fill;
    frame.rateFill = batteryPage.rateFill;
    show(frame);
}

void SpirometerPanel::service(uint32_t nowMs, bool fastBus, bool volumeCaptureActive)
{
    if (battery_.valid && nowMs - battery_.updatedMs >= kBatteryFreshMs) battery_.valid = false;
    const uint32_t startedUs = micros();
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(fastBus ? 1 : kTransferTimeoutMs);
    const bool gaugeAttempted = serviceBattery(nowMs);
    // Reduce the longest OLED data write on the slow bus while waiting for
    // breath onset or integrating flow. Keep the gauge on its normal cadence.
    const size_t chunkBytes = volumeCaptureActive && !fastBus ? kCaptureDisplayChunkBytes
                                                            : kDisplayChunkBytes;
    const bool displayAttempted = !gaugeAttempted && serviceDisplay(nowMs, chunkBytes);
    wire_.setTimeOut(previousTimeout);
    if (gaugeAttempted || displayAttempted)
    {
        const uint32_t elapsed = micros() - startedUs;
        auto& timing = gaugeAttempted ? gaugeTiming_ : displayTiming_;
        ++timing.attempts;
        timing.totalUs += elapsed;
        timing.maxUs = std::max(timing.maxUs, elapsed);
    }
}

bool SpirometerPanel::setDisplayPower(bool on)
{
    if (!display_)
    {
        displayRequested_ = on;
        return false;
    }
    if (displayPowerKnown_ && displayOn_ == on) return true;
    const uint8_t onCommands[] = {SSD1306_CHARGEPUMP, 0x14, SSD1306_SETCONTRAST, contrast_, SSD1306_DISPLAYON};
    constexpr uint8_t offCommand = SSD1306_DISPLAYOFF;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    const bool ok = on ? sendDisplayBytes(kDisplayCommands, onCommands, sizeof(onCommands))
                       : sendDisplayBytes(kDisplayCommands, &offCommand, 1);
    wire_.setTimeOut(previousTimeout);
    if (!ok) ++displayErrors_;
    else displayRequested_ = on;
    displayPowerKnown_ = ok;
    displayOn_ = ok && on;
    if (displayOn_)
    {
        frameTransfer_.queue();
    }
    return ok;
}

bool SpirometerPanel::setContrast(uint8_t contrast)
{
    if (display_ && displayRequested_)
    {
        const uint16_t previousTimeout = wire_.getTimeOut();
        wire_.setTimeOut(kTransferTimeoutMs);
        const uint8_t command[] = {SSD1306_SETCONTRAST, contrast};
        const bool ok = sendDisplayBytes(kDisplayCommands, command, sizeof(command));
        if (!ok)
        {
            ++displayErrors_;
            const uint8_t previousCommand[] = {SSD1306_SETCONTRAST, contrast_};
            if (!sendDisplayBytes(kDisplayCommands, previousCommand, sizeof(previousCommand))) ++displayErrors_;
        }
        wire_.setTimeOut(previousTimeout);
        if (!ok) return false;
    }
    contrast_ = contrast;
    return true;
}

bool SpirometerPanel::prepareDisplaySleep()
{
    if (!display_) return false;
    frameTransfer_.invalidate();
    constexpr uint8_t commands[] = {SSD1306_DISPLAYOFF, SSD1306_CHARGEPUMP, 0x10};
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    const bool ok = sendDisplayBytes(kDisplayCommands, commands, sizeof(commands));
    wire_.setTimeOut(previousTimeout);
    if (!ok) ++displayErrors_;
    displayPowerKnown_ = ok;
    displayOn_ = false;
    return ok;
}

bool SpirometerPanel::readGaugeHibernateConfig(uint16_t& config)
{
    if (!gaugeFound_) return false;
    const uint16_t previousTimeout = wire_.getTimeOut();
    wire_.setTimeOut(kTransferTimeoutMs);
    const bool ok = readGaugeWord(kGaugeHibernate, config);
    wire_.setTimeOut(previousTimeout);
    if (!ok) ++batteryErrors_;
    return ok;
}

const SpirometerBattery& SpirometerPanel::battery() const { return battery_; }
bool SpirometerPanel::hasGauge() const { return gaugeFound_; }
bool SpirometerPanel::hasDisplay() const { return display_.has_value(); }
uint32_t SpirometerPanel::batteryErrors() const { return batteryErrors_; }
uint32_t SpirometerPanel::displayErrors() const { return displayErrors_; }
int8_t SpirometerPanel::lastGaugeError() const { return lastGaugeError_; }
int8_t SpirometerPanel::lastDisplayError() const { return lastDisplayError_; }

// A single register read with no delay or retry. A missing reply never becomes
// a zero-volt or zero-percent battery reading.
bool SpirometerPanel::readGaugeWord(uint8_t reg, uint16_t& word)
{
    wire_.beginTransmission(kBatteryGaugeAddress);
    const bool queued = wire_.write(reg) == 1;
    const uint8_t status = wire_.endTransmission(!queued);
    if (status != 0 || !queued)
    {
        lastGaugeError_ = status ? status : -1;
        return false;
    }
    if (wire_.requestFrom(kBatteryGaugeAddress, 2) != 2)
    {
        lastGaugeError_ = -1;
        return false;
    }
    const int high = wire_.read();
    const int low = wire_.read();
    if (high < 0 || low < 0)
    {
        lastGaugeError_ = -1;
        return false;
    }
    word = static_cast<uint16_t>((high << 8) | low);
    return true;
}

bool SpirometerPanel::writeGaugeWord(uint8_t reg, uint16_t word)
{
    const uint8_t data[] = {reg, static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word)};
    wire_.beginTransmission(kBatteryGaugeAddress);
    const bool queued = wire_.write(data, sizeof(data)) == sizeof(data);
    const uint8_t status = wire_.endTransmission();
    if (!queued || status != 0) lastGaugeError_ = status ? status : -1;
    return queued && status == 0;
}

bool SpirometerPanel::wakeGauge()
{
    // Preserve the gauge's autonomous hibernate thresholds. Clear forced
    // sleep if a previous firmware left it enabled.
    uint16_t config = 0;
    if (!readGaugeWord(kGaugeConfig, config)) return false;
    if ((config & kGaugeSleepBit) == 0) return true;
    if (!writeGaugeWord(kGaugeConfig, config & ~kGaugeSleepBit) || !writeGaugeWord(kGaugeMode, 0) ||
        !readGaugeWord(kGaugeConfig, config)) return false;
    if (config & kGaugeSleepBit)
    {
        lastGaugeError_ = -4;
        return false;
    }
    gaugeWokeMs_ = millis();
    gaugeSettling_ = true;
    return true;
}

bool SpirometerPanel::serviceBattery(uint32_t nowMs)
{
    if (!gaugeFound_) return false;
    if (gaugeSettling_ && nowMs - gaugeWokeMs_ < kGaugeWakeSettleMs) return false;
    gaugeSettling_ = false;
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
                ++batteryErrors_;
                lastGaugeError_ = -3;
                battery_.valid = false;
                return true;
            }
            break;
        case 1:
            pendingBattery_.percent = word < 25600 ? word / 256.0f : 100.0f;
            break;
        case 2:
            pendingBattery_.changePerHour = static_cast<int16_t>(word) * 0.208f;
            pendingBattery_.updatedMs = nowMs;
            pendingBattery_.valid = true;
            battery_ = pendingBattery_;
            batteryStep_ = 0;
            return true;
    }
    ++batteryStep_;
    return true;
}

bool SpirometerPanel::sendDisplayBytes(uint8_t control, const uint8_t* bytes, size_t length)
{
    wire_.beginTransmission(kOledAddress);
    const bool controlQueued = wire_.write(control) == 1;
    const bool bytesQueued = wire_.write(bytes, length) == length;
    const uint8_t status = wire_.endTransmission();
    const bool ok = controlQueued && bytesQueued && status == 0;
    if (!ok) lastDisplayError_ = status ? status : -1;
    return ok;
}

// One transfer per foreground pass, including address commands and capture.
bool SpirometerPanel::serviceDisplay(uint32_t nowMs, size_t chunkBytes)
{
    if (!displayOn_ || !frameTransfer_.pending()) return false;
    if (displayRetry_ && nowMs - displayFailedMs_ < kDisplayRetryMs) return false;
    using Step = MediBrickPanel::OledFrameTransfer::Step;
    const auto step = frameTransfer_.service(display_->getBuffer(), chunkBytes,
        [this](uint8_t control, const uint8_t* bytes, size_t count) {
            return sendDisplayBytes(control, bytes, count);
        });
    displayRetry_ = step == Step::Failed;
    if (displayRetry_)
    {
        ++displayErrors_;
        displayFailedMs_ = nowMs;
        frameTransfer_.queue();
    }
    return step != Step::Idle;
}
