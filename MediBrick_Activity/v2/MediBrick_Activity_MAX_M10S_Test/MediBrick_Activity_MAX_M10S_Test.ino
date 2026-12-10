// Activity v2 MAX-M10S bench test for Feather ESP32-S3. Use USB Serial at 115200.
// The sketch sequences the switched supply, starts UART1, and configures UBX
// NAV-PVT in receiver RAM. Power starts off. Send ? for commands.
// Enable PPS monitoring in ActivityBrickV2Board.h if TP4 is wired.

#include <SparkFun_u-blox_GNSS_v3.h>
#include "../ActivityBrickV2Board.h"

constexpr unsigned long kRetryMs = 1000;
constexpr unsigned long kPvtTimeoutMs = 3000;
constexpr uint16_t kCommandWaitMs = 500;

using namespace ActivityBrickV2::Gnss;
using namespace ActivityBrickV2::Gnss::MaxM10s;
static_assert(kReceiver == Receiver::MaxM10s, "Select MAX-M10S in ActivityBrickV2Board.h for this sketch");

enum class ReceiverState { Off, Settling, Probing, Running };
ReceiverState receiverState = ReceiverState::Off;
SFE_UBLOX_GNSS_SERIAL gnss;
unsigned long poweredAtMs = 0;
unsigned long lastProbeMs = 0;
unsigned long lastPvtMs = 0;
unsigned long lastQuietReportMs = 0;
bool receivedPvt = false;
bool streaming = true;
bool receiverInfoKnown = false;
const char* lastProbeError = nullptr;
UBX_NAV_PVT_data_t lastPvt{};
float pvtRateHz = 0;

portMUX_TYPE ppsLock = portMUX_INITIALIZER_UNLOCKED;
volatile unsigned long ppsEdges = 0;
volatile unsigned long lastPpsUs = 0;
volatile unsigned long ppsPeriodUs = 0;

// Records the PPS edge count, time, and period using the Feather clock.
void ARDUINO_ISR_ATTR onPps()
{
    const unsigned long nowUs = micros();
    portENTER_CRITICAL_ISR(&ppsLock);
    if (ppsEdges > 0)
    {
        ppsPeriodUs = nowUs - lastPpsUs;
    }
    ppsEdges = ppsEdges + 1;
    lastPpsUs = nowUs;
    portEXIT_CRITICAL_ISR(&ppsLock);
}

// Copies the PPS count, time, and period under the interrupt lock.
// Prints their values or a waiting message if PPS has gone quiet.
void printPps()
{
    if (!kMonitorPps)
    {
        return;
    }
    portENTER_CRITICAL(&ppsLock);
    const unsigned long edges = ppsEdges;
    const unsigned long periodUs = ppsPeriodUs;
    const unsigned long edgeTimeUs = lastPpsUs;
    portEXIT_CRITICAL(&ppsLock);
    if (edges == 0 || micros() - edgeTimeUs > 2500000UL)
    {
        Serial.print(" PPS waiting");
    }
    else
    {
        Serial.printf(" PPS edges=%lu period=%lu us", edges, periodUs);
    }
}

// Prints fix information, valid UTC and position fields, and the observed rate.
void printPvt(const UBX_NAV_PVT_data_t& data)
{
    // NAV-PVT can arrive while the receiver is still acquiring satellites.
    const bool validFix = data.flags.bits.gnssFixOK &&
                          data.fixType >= 2 && data.fixType <= 4 &&
                          !data.flags3.bits.invalidLlh;

    Serial.printf("%s fix_type=%u satellites_used=%u",
                  validFix ? "Position fix" : "Receiver responding, no position fix",
                  data.fixType, data.numSV);
    if (data.valid.bits.validDate && data.valid.bits.validTime)
    {
        Serial.printf(" UTC=%04u-%02u-%02uT%02u:%02u:%02uZ",
                      data.year, data.month, data.day, data.hour, data.min, data.sec);
    }
    if (validFix)
    {
        Serial.printf(" lat=%.7f lon=%.7f hMSL=%.2f m hAcc=%.2f m",
                      data.lat / 1e7, data.lon / 1e7, data.hMSL / 1000.0, data.hAcc / 1000.0);
    }
    if (pvtRateHz > 0)
    {
        Serial.printf(" update=%.2f Hz", pvtRateHz);
    }
    printPps();
    Serial.println();
}

// Runs from the GNSS library's foreground callback dispatcher.
void onPvt(UBX_NAV_PVT_data_t* data)
{
    if (receiverState != ReceiverState::Running) return;

    const unsigned long nowMs = millis();
    if (receivedPvt && nowMs != lastPvtMs) pvtRateHz = 1000.0 / (nowMs - lastPvtMs);
    lastPvt = *data;
    receivedPvt = true;
    lastPvtMs = nowMs;
    if (streaming) printPvt(lastPvt);
}

// Puts both Feather UART pins in high impedance around GNSS power changes.
void releaseUartPins()
{
    pinMode(kUartRx, INPUT);
    pinMode(kUartTx, INPUT);
}

// Releases UART pins, starts optional PPS monitoring, and powers the GNSS rail.
// Leaves the settle interval to loop() before it starts UART1.
void enableReceiver()
{
    releaseUartPins();
    receivedPvt = false;
    pvtRateHz = 0;
    receiverInfoKnown = false;
    lastProbeError = nullptr;
    if (kMonitorPps)
    {
        portENTER_CRITICAL(&ppsLock);
        ppsEdges = 0;
        ppsPeriodUs = 0;
        portEXIT_CRITICAL(&ppsLock);
        attachInterrupt(digitalPinToInterrupt(kPps), onPps, RISING);
    }
    digitalWrite(kPowerEnable, HIGH);
    poweredAtMs = millis();
    receiverState = ReceiverState::Settling;
    Serial.println("GNSS power on. Waiting for the receiver.");
}

// Requests software backup once the receiver is running, releases UART and PPS,
// and turns off the switched GNSS supply.
void disableReceiver()
{
    if (receiverState == ReceiverState::Running)
    {
        // Request brief software backup before cutting the switched supply.
        // A true result from SparkFun means it saw no NACK.
        if (!gnss.powerOffWithInterrupt(1000, VAL_RXM_PMREQ_WAKEUPSOURCE_UARTRX, true, kCommandWaitMs))
        {
            Serial.println("Receiver rejected the backup request. Switching off GNSS power.");
        }
    }
    if (receiverState != ReceiverState::Settling)
    {
        Serial1.flush();
        Serial1.end();
    }
    releaseUartPins();
    if (kMonitorPps)
    {
        detachInterrupt(digitalPinToInterrupt(kPps));
    }
    digitalWrite(kPowerEnable, LOW);
    receiverState = ReceiverState::Off;
    Serial.println("GNSS power off. Send p to restart.");
}

void printReceiverInfo()
{
    Serial.printf("Receiver %s firmware %s %u.%02u\n", gnss.getModuleName(),
                  gnss.getFirmwareType(), gnss.getFirmwareVersionHigh(),
                  gnss.getFirmwareVersionLow());
}

// Probes UART1 and configures NAV-PVT streaming in receiver RAM.
// Keeps the receiver in the probing state on failure so loop() can retry.
void probeReceiver()
{
    if (!gnss.begin(Serial1, kCommandWaitMs))
    {
        lastProbeError = "No receiver response. Check BAT, GNSS_EN, and UART wiring.";
        if (streaming) Serial.println(lastProbeError);
        return;
    }
    if (!gnss.setUART1Output(COM_TYPE_UBX, VAL_LAYER_RAM, kCommandWaitMs) ||
        !gnss.setNavigationFrequency(kNavigationHz, VAL_LAYER_RAM, kCommandWaitMs) ||
        !gnss.setVal16(UBLOX_CFG_RATE_NAV, 1, VAL_LAYER_RAM, kCommandWaitMs) ||
        !gnss.setAutoPVTcallbackPtr(onPvt, VAL_LAYER_RAM, kCommandWaitMs))
    {
        lastProbeError = "Receiver responds, but UBX configuration failed. Retrying.";
        if (streaming) Serial.println(lastProbeError);
        return;
    }

    lastProbeError = nullptr;
    receiverInfoKnown = gnss.getModuleInfo(kCommandWaitMs);
    if (receiverInfoKnown)
    {
        printReceiverInfo();
    }
    else
    {
        Serial.println("Receiver responds. Firmware version query failed.");
    }

    gnss.checkCallbacks();
    lastPvtMs = lastQuietReportMs = millis();
    receiverState = ReceiverState::Running;
    Serial.printf("UBX NAV-PVT enabled at %u Hz in receiver RAM.\n", kNavigationHz);
}

void printHelp()
{
    Serial.println("Activity Brick v2 MAX-M10S test");
    Serial.println("  ?  Show this help");
    Serial.println("  p  Toggle GNSS power (off at startup)");
    Serial.println("  z  Pause or resume automatic serial reports. GNSS keeps running.");
    Serial.println("  s  Show receiver status and latest fresh navigation data");
}

void printStatus()
{
    const char* state = "off";
    switch (receiverState)
    {
        case ReceiverState::Off: break;
        case ReceiverState::Settling: state = "power settling"; break;
        case ReceiverState::Probing: state = "probing UART1"; break;
        case ReceiverState::Running: state = "running"; break;
    }
    Serial.printf("GNSS_EN (D10) %s | Receiver %s | UART1 %lu baud | Serial reports %s\n",
                  receiverState == ReceiverState::Off ? "LOW" : "HIGH", state,
                  static_cast<unsigned long>(kUartBaud), streaming ? "on" : "off");
    if (receiverState == ReceiverState::Probing && lastProbeError) Serial.println(lastProbeError);
    if (receiverState != ReceiverState::Running) return;

    if (receiverInfoKnown) printReceiverInfo();
    if (!receivedPvt)
    {
        Serial.println("Waiting for first NAV-PVT message.");
        return;
    }
    const unsigned long ageMs = millis() - lastPvtMs;
    Serial.printf("Latest NAV-PVT age=%lu ms\n", ageMs);
    if (ageMs < kPvtTimeoutMs) printPvt(lastPvt);
    else Serial.println("NAV-PVT stale.");
}

void handleCommand(int command)
{
    switch (command)
    {
        case '?':
            printHelp();
            break;
        case 'p':
            if (receiverState == ReceiverState::Off) enableReceiver();
            else disableReceiver();
            break;
        case 'z':
            streaming = !streaming;
            Serial.printf("GNSS serial reports %s.\n", streaming ? "on" : "off");
            break;
        case 's':
            printStatus();
            break;
    }
}

// Leaves GNSS power off and releases receiver signal pins at startup.
void setup()
{
    pinMode(kPowerEnable, OUTPUT);
    digitalWrite(kPowerEnable, LOW);
    releaseUartPins();
    pinMode(kExternalInterrupt, INPUT);
    pinMode(kReceiverReset, INPUT);
    pinMode(kPps, INPUT);

    Serial.begin(115200);
    const unsigned long startMs = millis();
    while (!Serial && millis() - startMs < 2000)
    {
        delay(1);
    }
    Serial.println("Activity Brick v2 MAX-M10S test. GNSS power is off. Send p to turn it on.");
    printHelp();
}

// Handles power toggles, advances power-up through settling and probing,
// and dispatches navigation messages or reports that they have timed out.
void loop()
{
    handleCommand(Serial.read());

    const unsigned long nowMs = millis();
    if (receiverState == ReceiverState::Settling && nowMs - poweredAtMs >= kPowerSettleMs)
    {
        // Wait for the supply to settle before driving UART pins. Probe immediately afterward.
        Serial1.begin(kUartBaud, SERIAL_8N1, kUartRx, kUartTx);
        receiverState = ReceiverState::Probing;
        lastProbeMs = nowMs - kRetryMs;
    }
    if (receiverState == ReceiverState::Probing && nowMs - lastProbeMs >= kRetryMs)
    {
        lastProbeMs = nowMs;
        probeReceiver();
    }
    if (receiverState == ReceiverState::Running)
    {
        // Read UART bytes and run queued callbacks in loop(). Watch NAV-PVT
        // arrival time regardless of whether the receiver has a position fix.
        gnss.checkUblox();
        gnss.checkCallbacks();
        const unsigned long checkedAtMs = millis();
        if (streaming && checkedAtMs - lastPvtMs >= kPvtTimeoutMs &&
            checkedAtMs - lastQuietReportMs >= kPvtTimeoutMs)
        {
            Serial.print("NAV-PVT timeout. No fresh navigation data.");
            printPps();
            Serial.println();
            lastQuietReportMs = checkedAtMs;
        }
    }
    delay(1);
}
