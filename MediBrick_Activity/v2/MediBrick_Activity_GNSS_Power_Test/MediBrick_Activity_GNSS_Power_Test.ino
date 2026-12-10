// Activity v2 battery and GNSS supply bench test for Feather ESP32-S3.
// Open USB Serial at 115200 baud. Send ? for commands.

#include <Arduino.h>
#include "../ActivityBrickV2Board.h"
#include "../Activity_Firmware/ActivityPanel.h"

namespace Board = ActivityBrickV2;
namespace Gnss = Board::Gnss;

constexpr uint32_t kReportIntervalMs = 5000;
constexpr uint32_t kDisplayIntervalMs = 250;

ActivityPanel panel(Wire);
bool busReady = false;
bool gnssEnabled = false;
bool streaming = true;
uint32_t lastReportMs = 0;
uint32_t lastDisplayMs = 0;

const char* socTrend(float rate)
{
    if (rate > 0) return "Rising";
    if (rate < 0) return "Falling";
    return "Steady";
}

void printHelp()
{
    Serial.println("Activity v2 GNSS Power and Battery Test");
    Serial.println("  1  Enable GNSS supply on D10");
    Serial.println("  0  Disable GNSS supply on D10");
    Serial.println("  i  Print one diagnostic report");
    Serial.println("  z  Toggle serial diagnostic streaming");
    Serial.println("  r  Retry OLED detection and initialization");
    Serial.println("  ?  Show this help");
}

void printDiagnostics()
{
    Serial.printf("GNSS_EN (D10) %s | I2C %s | MAX17048 %s | OLED %s\n",
                  gnssEnabled ? "HIGH" : "LOW", busReady ? "ready" : "unavailable",
                  panel.hasGauge() ? "detected" : "unavailable",
                  panel.hasDisplay() ? "detected" : "unavailable");
    if (busReady && !panel.hasDisplay())
    {
        const auto status = panel.displayProbeStatus();
        if (status != 0)
            Serial.printf("OLED 0x%02X probe failed. Wire status %u.\n",
                          Board::Panel::kOledAddress, status);
        else
            Serial.printf("OLED 0x%02X acknowledged, but display initialization failed.\n",
                          Board::Panel::kOledAddress);
    }
    const auto& battery = panel.battery();
    float voltage;
    if (battery.valid)
    {
        Serial.printf("BAT %.3f V | SOC %.1f%% | Estimated SOC trend %s (%+.2f %%/h)\n",
                      battery.voltage, battery.percent, socTrend(battery.changePerHour),
                      battery.changePerHour);
    }
    else if (panel.latestBatteryVoltage(voltage))
    {
        Serial.printf("BAT %.3f V | SOC estimate unavailable\n", voltage);
    }
    else
    {
        Serial.println("BAT voltage and SOC estimate unavailable");
    }
    Serial.printf("I2C errors since boot: gauge %lu, OLED %lu\n",
                  static_cast<unsigned long>(panel.batteryErrors()),
                  static_cast<unsigned long>(panel.displayErrors()));
}

void updateDisplay()
{
    ActivityPanelText text{};
    const auto& battery = panel.battery();
    float voltage;
    if (battery.valid)
    {
        snprintf(text.lines[0], sizeof(text.lines[0]), "BAT %.2f V  %.0f%%", battery.voltage, battery.percent);
        snprintf(text.lines[1], sizeof(text.lines[1]), "SOC %s", socTrend(battery.changePerHour));
        snprintf(text.lines[2], sizeof(text.lines[2]), "%+.2f %%/h", battery.changePerHour);
    }
    else if (panel.latestBatteryVoltage(voltage))
    {
        snprintf(text.lines[0], sizeof(text.lines[0]), "BAT %.2f V", voltage);
        snprintf(text.lines[1], sizeof(text.lines[1]), "SOC unavailable");
    }
    else
    {
        snprintf(text.lines[0], sizeof(text.lines[0]), "%s",
                 panel.hasGauge() ? "BAT no reading" : "Gauge unavailable");
    }
    snprintf(text.lines[3], sizeof(text.lines[3]), "GNSS EN %s", gnssEnabled ? "ON" : "OFF");
    panel.show(text);
}

void setup()
{
    pinMode(Gnss::kPowerEnable, OUTPUT);
    digitalWrite(Gnss::kPowerEnable, LOW);
    // Leave the receiver signals high-impedance during the supply test.
    pinMode(Gnss::kUartRx, INPUT);
    pinMode(Gnss::kUartTx, INPUT);
    pinMode(Gnss::kReceiverReset, INPUT);
    pinMode(Gnss::kExternalInterrupt, INPUT);
    pinMode(Gnss::kSafeboot, INPUT);
    pinMode(Gnss::kPps, INPUT);
    pinMode(Gnss::ZedF9p::kUart2Rx, INPUT);
    pinMode(Gnss::ZedF9p::kUart2Tx, INPUT);

    Serial.begin(115200);
    busReady = Wire.begin(Board::I2c::kSda, Board::I2c::kScl, Board::I2c::kClockHz);
    if (busReady) panel.begin(Board::I2c::kClockHz);
    printHelp();
    updateDisplay();
}

void loop()
{
    const int command = Serial.read();
    switch (command)
    {
        case '0':
        case '1':
            gnssEnabled = command == '1';
            digitalWrite(Gnss::kPowerEnable, gnssEnabled ? HIGH : LOW);
            Serial.printf("GNSS_EN (D10) %s\n", gnssEnabled ? "HIGH" : "LOW");
            updateDisplay();
            break;
        case 'i':
            printDiagnostics();
            lastReportMs = millis();
            break;
        case 'z':
            streaming = !streaming;
            Serial.printf("Diagnostic streaming %s\n", streaming ? "on" : "off");
            break;
        case 'r':
            if (busReady)
            {
                panel.beginDisplay(Board::I2c::kClockHz);
                updateDisplay();
            }
            printDiagnostics();
            lastReportMs = millis();
            break;
        case '?':
            printHelp();
            break;
    }

    const uint32_t nowMs = millis();
    if (busReady)
    {
        panel.service(nowMs, true);
        if (nowMs - lastDisplayMs >= kDisplayIntervalMs)
        {
            lastDisplayMs = nowMs;
            updateDisplay();
        }
    }
    if (streaming && Serial && nowMs - lastReportMs >= kReportIntervalMs)
    {
        lastReportMs = nowMs;
        printDiagnostics();
    }
    delay(1);
}
