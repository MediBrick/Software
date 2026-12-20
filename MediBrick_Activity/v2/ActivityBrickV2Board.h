#pragma once

#include <stdint.h>

namespace ActivityBrickV2
{
namespace I2c
{
constexpr uint8_t kSda = 3;
constexpr uint8_t kScl = 4;
constexpr uint32_t kClockHz = 100000;
}

namespace Panel
{
constexpr uint8_t kOledAddress = 0x3C;
constexpr uint8_t kBatteryGaugeAddress = 0x36;
constexpr uint8_t kWidth = 128;
constexpr uint8_t kHeight = 32;
}

namespace Bmi323
{
constexpr uint8_t kAddress = 0x68;
constexpr uint8_t kDataReady = 5; // J1 pin 4, BMI323 INT1
constexpr uint8_t kInt2 = 15; // J1 pin 5, optional
constexpr bool kUseInt2 = false;
constexpr uint16_t kSampleRateHz = 100;
constexpr uint8_t kAccelRangeG = 4;
constexpr uint16_t kGyroRangeDps = 500;
constexpr uint8_t kOdrSetting = 0x08; // BMI3_ACC_ODR_100HZ and BMI3_GYR_ODR_100HZ
constexpr uint8_t kAccelRangeSetting = 1; // BMI3_ACC_RANGE_4G
constexpr uint8_t kGyroRangeSetting = 2; // BMI3_GYR_RANGE_500DPS
constexpr uint8_t kModeSetting = 0x03; // BMI3_ACC_MODE_LOW_PWR and BMI3_GYR_MODE_LOW_PWR
constexpr uint8_t kAveragingSetting = 0x02; // BMI3_ACC_AVG4 and BMI3_GYR_AVG4
// Signed native axes used by UUtzinger_AxisMap: X=1, Y=2, Z=3.
constexpr int8_t kForwardAxis = 1;
constexpr int8_t kRightAxis = -2;
}

namespace Bmm350
{
constexpr uint8_t kAddress = 0x14;
constexpr uint8_t kDataReady = 6; // J1 pin 6
constexpr uint8_t kSampleRateHz = 25;
constexpr uint8_t kOdrSetting = 0x06; // BMM350_DATA_RATE_25HZ
constexpr uint8_t kAveragingSetting = 2; // BMM350_AVERAGING_4
constexpr int8_t kForwardAxis = 1;
constexpr int8_t kRightAxis = 2;
}

namespace Bmp581
{
constexpr uint8_t kAddress = 0x46;
constexpr uint8_t kDataReady = 9; // J1 pin 7
constexpr uint8_t kSampleRateHz = 25;
constexpr uint8_t kOdrSetting = 0x14; // BMP5_ODR_25_HZ
constexpr uint8_t kTemperatureOsrSetting = 0; // 1x
constexpr uint8_t kPressureOsrSetting = 3; // 8x
}

constexpr uint8_t kWakeButton = 12; // Active low, Feather D12

namespace Power
{
// Stock Activity has no VBUS sense. Set to 37 (Feather MI) only with a
// dedicated, active-high 3.3 V VBUS detector and with SPI MISO unused.
constexpr int8_t kUsbSense = -1;
constexpr float kShutdownVoltage = 3.30f;
constexpr float kRestartVoltage = 3.50f;
}

namespace Gnss
{
enum class Receiver { None, MaxM10s, ZedF9p };
constexpr Receiver kReceiver = Receiver::MaxM10s;

constexpr uint8_t kUartRx = 38; // Feather RX, J1 pin 9 (receiver TX)
constexpr uint8_t kUartTx = 39; // Feather TX, J1 pin 8 (receiver RX)
constexpr uint8_t kPowerEnable = 10; // Active high, J1 pin 10
constexpr uint8_t kExternalInterrupt = 14; // Optional, J1 pin 11
constexpr uint8_t kReceiverReset = 11; // Optional, J1 pin 12
constexpr uint8_t kSafeboot = 8; // Service-only, J1 pin 13
constexpr uint8_t kPps = 36; // Optional jumper from TP4 (MAX) or TP7 (ZED) to Feather SCK
constexpr bool kMonitorPps = false; // Enable only when the PPS jumper is fitted

namespace MaxM10s
{
constexpr uint32_t kUartBaud = 9600;
constexpr uint8_t kNavigationHz = 1;
// Power-good is not on J1. Allow the switched rail to settle before UART probing.
constexpr unsigned long kPowerSettleMs = 500;
}

namespace ZedF9p
{
constexpr uint8_t kUart2Rx = 18; // Feather A0, J1 pin 14 (receiver TX2)
constexpr uint8_t kUart2Tx = 17; // Feather A1, J1 pin 15 (receiver RX2)
constexpr uint8_t kRtkStatus = 16; // Feather A2, J1 pin 16
}
}
}
