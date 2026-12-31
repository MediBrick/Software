#include "AfePanel.h"

#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <algorithm>
#include <cstring>
#include <optional>

#include "../../Common/OledFrameTransfer.h"
#include "../../Common/PanelPages.h"

namespace {

constexpr uint8_t kGaugeAddress = 0x36;
constexpr uint8_t kOledAddress = 0x3c;
constexpr uint32_t kPollMs = 2000;
constexpr uint32_t kRetryMs = 5000;
constexpr uint16_t kTimeoutMs = 3;

struct Request {
    AfePanelView view{};
    uint32_t hz = 100000;
    uint32_t restart = 0;
    bool oledOn = true;
    uint8_t contrast = 0x8f;
    bool stop = false;
};

portMUX_TYPE panelLock = portMUX_INITIALIZER_UNLOCKED;
Request requested;
AfePanelStatus published;
std::optional<Adafruit_SSD1306> oled;
MediBrickPanel::OledFrameTransfer frame;
AfePanelStatus state;
AfePanelView previousView{};
bool viewKnown = false;
bool oledOn = false;
uint8_t contrast = 0;
uint32_t gaugeAttemptMs = 0;
uint32_t oledAttemptMs = 0;
uint32_t gaugeSettledMs = 0;
bool gaugeSettling = false;
uint8_t gaugeStep = 0;
uint16_t gaugeWords[3]{};
uint32_t gaugeStartMs = 0;
uint32_t lastRenderMs = 0;

void publish() {
    state.frameBytes = frame.transferredBytes();
    portENTER_CRITICAL(&panelLock);
    published = state;
    portEXIT_CRITICAL(&panelLock);
}

bool oledWrite(uint8_t control, const uint8_t* bytes, size_t length) {
    const uint32_t startUs = micros();
    Wire.beginTransmission(kOledAddress);
    const bool controlOk = Wire.write(control) == 1;
    const bool dataOk = Wire.write(bytes, length) == length;
    const uint8_t status = Wire.endTransmission();
    state.maxOledUs = std::max(state.maxOledUs, micros() - startUs);
    return !status && controlOk && dataOk;
}

bool gaugeRead(uint8_t reg, uint16_t& word) {
    const uint32_t startUs = micros();
    Wire.beginTransmission(kGaugeAddress);
    const bool queued = Wire.write(reg) == 1;
    const uint8_t status = Wire.endTransmission(false);
    const bool ok = queued && status == 0 && Wire.requestFrom(kGaugeAddress, 2) == 2;
    if (ok) {
        const auto high = static_cast<uint8_t>(Wire.read());
        const auto low = static_cast<uint8_t>(Wire.read());
        word = (uint16_t(high) << 8) | low;
    }
    state.maxGaugeUs = std::max(state.maxGaugeUs, micros() - startUs);
    return ok;
}

bool gaugeWrite(uint8_t reg, uint16_t word) {
    const uint32_t startUs = micros();
    const uint8_t bytes[] = {reg, static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word)};
    Wire.beginTransmission(kGaugeAddress);
    const bool queued = Wire.write(bytes, sizeof bytes) == sizeof bytes;
    const uint8_t status = Wire.endTransmission();
    state.maxGaugeUs = std::max(state.maxGaugeUs, micros() - startUs);
    return queued && status == 0;
}

bool serviceGauge(uint32_t now) {
    if (state.fresh && now - state.batteryMs >= 3 * kPollMs) state.fresh = false;
    if (!state.gauge) {
        if (now - gaugeAttemptMs < kRetryMs) return false;
        gaugeAttemptMs = now;
        uint16_t version, config;
        state.gauge = gaugeRead(0x08, version) && (version & 0xfff0) == 0x0010 &&
                      gaugeRead(0x0c, config) && (!(config & 0x0080) || gaugeWrite(0x0c, config & ~0x0080));
        if (state.gauge) {
            gaugeSettledMs = now;
            gaugeSettling = true;
            gaugeStartMs = now - kPollMs;
        } else ++state.gaugeErrors;
        return true;
    }
    if (gaugeSettling && now - gaugeSettledMs < 1100) return false;
    gaugeSettling = false;
    if (!gaugeStep && now - gaugeStartMs < kPollMs) return false;
    if (!gaugeStep) gaugeStartMs = now;
    constexpr uint8_t registers[] = {0x02, 0x04, 0x16};
    if (!gaugeRead(registers[gaugeStep], gaugeWords[gaugeStep])) {
        state.fresh = state.gauge = false;
        gaugeStep = 0;
        gaugeAttemptMs = now;
        ++state.gaugeErrors;
    } else if (++gaugeStep == 3) {
        gaugeStep = 0;
        state.voltage = gaugeWords[0] * 0.000078125f;
        state.percent = std::min(100.0f, gaugeWords[1] / 256.0f);
        state.rate = static_cast<int16_t>(gaugeWords[2]) * 0.208f;
        state.fresh = state.voltage <= 4.5f;
        state.hadBattery = state.hadBattery || state.fresh;
        state.batteryMs = now;
    }
    return true;
}

bool setOledPower(bool on, uint8_t level) {
    const uint8_t off[] = {0xae, 0x8d, 0x10};
    const uint8_t enable[] = {0x8d, 0x14, 0x81, level, 0xaf};
    return on ? oledWrite(0, enable, sizeof enable) : oledWrite(0, off, sizeof off);
}

void loseOled(uint32_t now) {
    oled.reset();
    frame.invalidate();
    state.oled = false;
    viewKnown = false;
    oledAttemptMs = now;
    ++state.oledErrors;
}

void serviceOled(const Request& request, uint32_t now) {
    if (!state.oled) {
        if (!request.oledOn || now - oledAttemptMs < kRetryMs) return;
        oledAttemptMs = now;
        constexpr uint8_t nop = 0xe3;
        if (!oledWrite(0, &nop, 1)) { loseOled(now); return; }
        oled.emplace(128, 32, &Wire, -1, state.activeHz, state.activeHz);
        if (!oled->begin(SSD1306_SWITCHCAPVCC, kOledAddress, false, false) ||
            !setOledPower(true, request.contrast)) { loseOled(now); return; }
        oled->setTextSize(1);
        oled->setTextWrap(false);
        oled->setTextColor(SSD1306_WHITE);
        state.oled = oledOn = true;
        contrast = request.contrast;
        return;
    }
    if (oledOn != request.oledOn) {
        if (!setOledPower(request.oledOn, request.contrast)) { loseOled(now); return; }
        oledOn = request.oledOn;
        contrast = request.contrast;
        viewKnown = false;
        frame.invalidate();
        return;
    }
    if (!oledOn) return;
    if (contrast != request.contrast) {
        const uint8_t command[] = {0x81, request.contrast};
        if (!oledWrite(0, command, sizeof command)) { loseOled(now); return; }
        contrast = request.contrast;
        return;
    }

    const auto& view = request.view;
    if (!viewKnown || view.batteryPage != previousView.batteryPage ||
        (!frame.pending() && now - lastRenderMs >= 500)) {
        oled->clearDisplay();
        if (view.batteryPage) {
            const char* unavailable = !state.gauge ? "Gauge unavailable" :
                !state.fresh ? state.hadBattery ? "Battery stale" : "No valid reading" :
                state.voltage <= 2.5f ? "No battery" : nullptr;
            MediBrickPanel::drawBatteryPage(*oled, MediBrickPanel::batteryPage(
                state.percent, state.voltage, state.rate, unavailable));
        } else {
            for (uint8_t row = 0; row < 4; ++row) {
                oled->setCursor(0, row * 8);
                oled->print(view.lines[row]);
            }
        }
        previousView = view;
        viewKnown = true;
        lastRenderMs = now;
        frame.queue();
    }
    using Step = MediBrickPanel::OledFrameTransfer::Step;
    if (frame.service(oled->getBuffer(), 12, oledWrite) == Step::Failed) loseOled(now);
}

void openBus(uint32_t hz, uint32_t now) {
    oled.reset();
    state.oled = state.gauge = state.fresh = false;
    viewKnown = false;
    frame.invalidate();
    gaugeStep = 0;
    gaugeAttemptMs = oledAttemptMs = now - kRetryMs;
    state.busClosed = state.busClosed || Wire.end();
    state.activeHz = 0;
    state.restartOk = state.busClosed && Wire.begin();
    if (state.restartOk) {
        Wire.setTimeOut(kTimeoutMs);
        state.restartOk = Wire.setClock(hz);
        state.busClosed = false;
        if (state.restartOk) state.activeHz = hz;
        else state.busClosed = Wire.end();
    }
    ++state.recovered;
}

void runPanel(void*) {
    uint32_t lastRestart = 0;
    uint32_t clockAttempt = 0;
    uint32_t lastBusMs = millis() - kRetryMs;
    for (;;) {
        Request request;
        portENTER_CRITICAL(&panelLock);
        request = requested;
        portEXIT_CRITICAL(&panelLock);
        if (request.stop) {
            state.sleepAcknowledged = !state.oled || setOledPower(false, request.contrast);
            state.busClosed = state.busClosed || Wire.end();
            state.activeHz = 0;
            oled.reset();
            frame.invalidate();
            state.oled = state.gauge = state.fresh = false;
            state.stopped = true;
            publish();
            vTaskDelete(nullptr);
        }

        const uint32_t now = millis();
        if (lastRestart != request.restart || clockAttempt != request.hz ||
            (!state.activeHz && now - lastBusMs >= kRetryMs)) {
            lastRestart = request.restart;
            clockAttempt = request.hz;
            lastBusMs = now;
            openBus(request.hz, now);
        } else if (state.activeHz && !serviceGauge(now)) {
            serviceOled(request, now);
        }
        publish();
        vTaskDelay(1);
    }
}

} // namespace

bool startAfePanel() {
    portENTER_CRITICAL(&panelLock);
    requested.stop = false;
    portEXIT_CRITICAL(&panelLock);
    state.stopped = false;
    publish();
    if (xTaskCreatePinnedToCore(runPanel, "afe-panel", 4096, nullptr, 1, nullptr, 0) == pdPASS) return true;
    state.stopped = true;
    publish();
    return false;
}

void setAfePanelView(const AfePanelView& view) {
    portENTER_CRITICAL(&panelLock);
    requested.view = view;
    portEXIT_CRITICAL(&panelLock);
}

void configureAfePanel(uint32_t hz, bool oledOn, uint8_t contrast, bool restart) {
    portENTER_CRITICAL(&panelLock);
    requested.hz = hz;
    requested.oledOn = oledOn;
    requested.contrast = contrast;
    if (restart) ++requested.restart;
    portEXIT_CRITICAL(&panelLock);
}

void stopAfePanel() {
    portENTER_CRITICAL(&panelLock);
    requested.stop = true;
    portEXIT_CRITICAL(&panelLock);
}

AfePanelStatus afePanelStatus() {
    portENTER_CRITICAL(&panelLock);
    const AfePanelStatus snapshot = published;
    portEXIT_CRITICAL(&panelLock);
    return snapshot;
}
