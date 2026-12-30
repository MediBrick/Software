#include "GnssReceiver.h"

#include "../ActivityBrickV2Board.h"

namespace GnssBoard = ActivityBrickV2::Gnss;

GnssReceiver *GnssReceiver::callbackOwner = nullptr;

void GnssReceiver::initializePowerOff()
{
    releasePins();
    pinMode(GnssBoard::kPowerEnable, OUTPUT);
    digitalWrite(GnssBoard::kPowerEnable, LOW);
}

bool GnssReceiver::requestPower(bool on)
{
    if (on && GnssBoard::kReceiver != GnssBoard::Receiver::MaxM10s) return false;
    if (!worker) {
        if (!on) return true;
        if (xTaskCreate(runTask, "ActivityGNSS", 6144, this, 1, &worker) != pdPASS) return false;
    }
    const uint32_t command = ((powerCommand + 2U) & ~1U) | static_cast<uint32_t>(on);
    if (xTaskNotify(worker, command, eSetValueWithOverwrite) != pdPASS) return false;
    powerCommand = command;
    return true;
}

bool GnssReceiver::requestedOn() const
{ return (powerCommand & 1U) != 0; }

void GnssReceiver::requestRate(uint8_t hz)
{
    if (hz >= 1 && hz <= kMaxRateHz) requestedRateHz_.store(hz);
}

bool GnssReceiver::powerIsOff()
{
    const Status current = status();
    return current.state == State::Off && (!worker || current.acknowledgedPowerCommand == powerCommand);
}

GnssReceiver::Status GnssReceiver::status()
{
    portENTER_CRITICAL(&statusLock);
    const Status result = status_;
    portEXIT_CRITICAL(&statusLock);
    return result;
}

bool GnssReceiver::validPosition(const UBX_NAV_PVT_data_t &pvt)
{
    return pvt.flags.bits.gnssFixOK && pvt.fixType >= 2 && pvt.fixType <= 4 &&
           !pvt.flags3.bits.invalidLlh;
}

void GnssReceiver::runTask(void *context)
{
    static_cast<GnssReceiver *>(context)->run();
}

void GnssReceiver::run()
{
    callbackOwner = this;
    for (;;) {
        uint32_t request;
        const TickType_t wait = status_.state == State::Off ? portMAX_DELAY : pdMS_TO_TICKS(10);
        if (xTaskNotifyWait(0, UINT32_MAX, &request, wait) == pdTRUE) {
            const bool on = (request & 1U) != 0;
            if (on && status_.state == State::Off) enable();
            if (!on && status_.state != State::Off) disable();
            portENTER_CRITICAL(&statusLock);
            status_.acknowledgedPowerCommand = request;
            portEXIT_CRITICAL(&statusLock);
        }
        service();
    }
}

// Release logic-level signals around rail changes to avoid powering the
// receiver through UART. Optional reset and EXTINT remain inputs.
void GnssReceiver::releasePins()
{
    pinMode(GnssBoard::kUartRx, INPUT);
    pinMode(GnssBoard::kUartTx, INPUT);
    pinMode(GnssBoard::kReceiverReset, INPUT);
    pinMode(GnssBoard::kExternalInterrupt, INPUT);
}

void GnssReceiver::changeState(State state, const char *errorOperation)
{
    const uint32_t now = millis();
    portENTER_CRITICAL(&statusLock);
    status_.state = state;
    status_.stateSinceMs = now;
    if (errorOperation) {
        status_.lastErrorOperation = errorOperation;
        ++status_.failures;
    }
    if (state == State::Off || state == State::Settling) {
        status_.havePvt = false;
        status_.versionKnown = false;
        status_.sampleIntervalUs = 0;
        status_.configuredRateHz = 0;
        rateSampleReady = false;
        failedRateHz = 0;
        pvtTimedOut = false;
    }
    portEXIT_CRITICAL(&statusLock);
}

void GnssReceiver::recordFailure(const char *operation)
{
    portENTER_CRITICAL(&statusLock);
    status_.lastErrorOperation = operation;
    ++status_.failures;
    portEXIT_CRITICAL(&statusLock);
}

void GnssReceiver::enable()
{
    releasePins();
    changeState(State::Settling);
    digitalWrite(GnssBoard::kPowerEnable, HIGH);
}

void GnssReceiver::disable()
{
    if (uartOpen) {
        receiver.end();
        Serial1.end();
        uartOpen = false;
    }
    releasePins();
    digitalWrite(GnssBoard::kPowerEnable, LOW);
    changeState(State::Off);
}

// Advance a single configuration transaction per pass so power-off can
// interrupt startup between waits. The settings live in receiver RAM.
void GnssReceiver::configure()
{
    bool ok = true;
    const char *operation = nullptr;
    switch (configStep) {
        case ConfigStep::Output:
            operation = "set UART1 UBX output";
            ok = receiver.setUART1Output(COM_TYPE_UBX, VAL_LAYER_RAM, kCommandWaitMs);
            configStep = ConfigStep::Rate;
            break;
        case ConfigStep::Rate:
            operation = "set navigation frequency";
            ok = applyRate(requestedRateHz_.load());
            configStep = ConfigStep::Divider;
            break;
        case ConfigStep::Divider:
            operation = "set navigation divider";
            ok = receiver.setVal16(UBLOX_CFG_RATE_NAV, 1, VAL_LAYER_RAM, kCommandWaitMs);
            configStep = ConfigStep::Version;
            break;
        case ConfigStep::Version:
            if (receiver.getModuleInfo(kCommandWaitMs)) {
                const uint8_t major = receiver.getFirmwareVersionHigh(kCommandWaitMs);
                const uint8_t minor = receiver.getFirmwareVersionLow(kCommandWaitMs);
                portENTER_CRITICAL(&statusLock);
                status_.versionKnown = true;
                status_.firmwareMajor = major;
                status_.firmwareMinor = minor;
                portEXIT_CRITICAL(&statusLock);
            }
            configStep = ConfigStep::Pvt;
            break;
        case ConfigStep::Pvt:
            operation = "enable NAV-PVT";
            ok = receiver.setAutoPVTcallbackPtr(onPvt, VAL_LAYER_RAM, kCommandWaitMs);
            configStep = ConfigStep::CheckPvt;
            break;
        case ConfigStep::CheckPvt: {
            operation = "verify NAV-PVT rate";
            uint8_t rate = 0;
            ok = receiver.getVal8(UBLOX_CFG_MSGOUT_UBX_NAV_PVT_UART1, &rate, VAL_LAYER_RAM, kCommandWaitMs)
                 && rate == 1;
            if (ok) changeState(State::Receiving);
            break;
        }
    }
    if (!ok) {
        nextProbeMs = millis() + kRetryMs;
        changeState(State::ConfigError, operation);
    }
}

bool GnssReceiver::applyRate(uint8_t hz)
{
    if (!receiver.setNavigationFrequency(hz, VAL_LAYER_RAM, kCommandWaitMs)) return false;
    portENTER_CRITICAL(&statusLock);
    status_.configuredRateHz = hz;
    status_.sampleIntervalUs = 0;
    portEXIT_CRITICAL(&statusLock);
    rateSampleReady = false;
    failedRateHz = 0;
    return true;
}

void GnssReceiver::service()
{
    const uint32_t now = millis();
    switch (status_.state) {
        case State::Off:
            break;
        case State::Settling:
            if (now - status_.stateSinceMs >= GnssBoard::MaxM10s::kPowerSettleMs) {
                Serial1.begin(GnssBoard::MaxM10s::kUartBaud, SERIAL_8N1,
                              GnssBoard::kUartRx, GnssBoard::kUartTx);
                uartOpen = true;
                nextProbeMs = now;
                changeState(State::Probing);
            }
            break;
        case State::Probing:
        case State::NoResponse:
        case State::ConfigError:
            if (static_cast<int32_t>(now - nextProbeMs) >= 0) {
                if (receiver.begin(Serial1, kCommandWaitMs)) {
                    configStep = ConfigStep::Output;
                    changeState(State::Configuring);
                } else {
                    nextProbeMs = millis() + kRetryMs;
                    changeState(State::NoResponse, "probe UART1");
                }
            }
            break;
        case State::Configuring:
            configure();
            break;
        case State::Receiving: {
            const uint8_t requested = requestedRateHz_.load();
            if (requested != status_.configuredRateHz &&
                (requested != failedRateHz || now - rateFailedMs >= kRetryMs) && !applyRate(requested)) {
                failedRateHz = requested;
                rateFailedMs = millis();
                recordFailure("change navigation frequency");
            }
            receiver.checkUblox();
            receiver.checkCallbacks();
            const uint32_t lastPvtMs = status_.havePvt ? status_.receivedMs : status_.stateSinceMs;
            const bool timedOut = millis() - lastPvtMs >= kPvtTimeoutMs;
            if (timedOut && !pvtTimedOut) recordFailure("receive NAV-PVT (timeout)");
            pvtTimedOut = timedOut;
            break;
        }
    }
}

// SparkFun dispatches callbacks in the worker. Retain the newest complete
// record even while the receiver is acquiring and provides no valid fix.
void GnssReceiver::savePvt(const UBX_NAV_PVT_data_t &pvt)
{
    const uint32_t receivedUs = micros();
    const uint32_t receivedMs = millis();
    portENTER_CRITICAL(&statusLock);
    const uint32_t intervalUs = receivedUs - status_.receivedUs;
    if (rateSampleReady && intervalUs > 0 && intervalUs < kPvtTimeoutMs * 1000UL) {
        status_.sampleIntervalUs = intervalUs;
    } else {
        status_.sampleIntervalUs = 0;
    }
    rateSampleReady = true;
    status_.pvt = pvt;
    status_.receivedUs = receivedUs;
    status_.receivedMs = receivedMs;
    ++status_.sequence;
    status_.havePvt = true;
    portEXIT_CRITICAL(&statusLock);
}

void GnssReceiver::onPvt(UBX_NAV_PVT_data_t *pvt)
{
    callbackOwner->savePvt(*pvt);
}
