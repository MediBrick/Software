#pragma once

#include <Arduino.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <atomic>
#include <freertos/task.h>
#include "../ActivityBrickV2Board.h"

// Only the GNSS task touches UART1 and the receiver after startup. The sensor
// loop requests power changes and takes short, locked copies of the latest PVT.
class GnssReceiver
{
public:
    enum class State { Off, Settling, Probing, NoResponse, Configuring, ConfigError, Receiving };

    struct Status {
        State state = State::Off;
        uint32_t acknowledgedPowerCommand = 0;
        uint32_t stateSinceMs = 0;
        bool versionKnown = false;
        uint8_t firmwareMajor = 0;
        uint8_t firmwareMinor = 0;
        bool havePvt = false;
        uint32_t sequence = 0;
        uint32_t receivedUs = 0;
        uint32_t receivedMs = 0;
        uint32_t sampleIntervalUs = 0;
        uint8_t configuredRateHz = 0;
        const char *lastErrorOperation = nullptr;
        uint32_t failures = 0;
        UBX_NAV_PVT_data_t pvt{};
    };

    static constexpr uint32_t kPvtTimeoutMs = 3000;
    static constexpr uint8_t kMaxRateHz = 3; // MAX-M10S default constellation configuration.

    // Called before any UART or worker is started. The state is not persisted.
    void initializePowerOff();

    // Start the worker on the first explicit power-on request. A single pending
    // notification retains the most recent request, even during a receiver wait.
    bool requestPower(bool on);
    void requestRate(uint8_t hz);

    bool requestedOn() const;
    bool powerIsOff();
    Status status();
    static bool validPosition(const UBX_NAV_PVT_data_t &pvt);

private:
    static constexpr uint32_t kRetryMs = 1000;
    static constexpr uint16_t kCommandWaitMs = 250;
    enum class ConfigStep { Output, Rate, Divider, Version, Pvt, CheckPvt };

    SFE_UBLOX_GNSS_SERIAL receiver;
    TaskHandle_t worker = nullptr;
    uint32_t powerCommand = 0; // Owned by the firmware loop. The low bit is the requested power state.
    bool uartOpen = false;
    ConfigStep configStep = ConfigStep::Output;
    uint32_t nextProbeMs = 0;
    std::atomic<uint8_t> requestedRateHz_{ActivityBrickV2::Gnss::MaxM10s::kNavigationHz};
    uint8_t failedRateHz = 0;
    uint32_t rateFailedMs = 0;
    bool rateSampleReady = false;
    bool pvtTimedOut = false;
    portMUX_TYPE statusLock = portMUX_INITIALIZER_UNLOCKED;
    Status status_{};

    static void runTask(void *context);
    void run();
    static void releasePins();
    void changeState(State state, const char *errorOperation = nullptr);
    void recordFailure(const char *operation);
    void enable();
    void disable();
    void configure();
    bool applyRate(uint8_t hz);
    void service();
    void savePvt(const UBX_NAV_PVT_data_t &pvt);

    // SparkFun's PVT callback has no context argument. UART1 has one receiver.
    static GnssReceiver *callbackOwner;
    static void onPvt(UBX_NAV_PVT_data_t *pvt);
};
