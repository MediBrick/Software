#pragma once

#include <Adafruit_GFX.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace MediBrickPanel {

struct BatteryPage {
    char lines[4][22]{};
    int fill = -1;
    int rateFill = 0;
};

inline BatteryPage batteryPage(float percent, float voltage, float rate, const char* unavailable = nullptr) {
    BatteryPage page;
    if (unavailable) {
        std::snprintf(page.lines[0], sizeof page.lines[0], "Battery");
        std::snprintf(page.lines[1], sizeof page.lines[1], "%s", unavailable);
        return page;
    }
    percent = std::clamp(percent, 0.0f, 100.0f);
    page.fill = std::lround(percent * 55 / 100);
    page.rateFill = std::lround(std::clamp(rate / 10, -1.0f, 1.0f) * 30);
    std::snprintf(page.lines[0], sizeof page.lines[0], "%+.1f%%/h", rate);
    std::snprintf(page.lines[1], sizeof page.lines[1], "%.2f V", voltage);
    std::snprintf(page.lines[2], sizeof page.lines[2], "%.0f%%", percent);
    if (percent < 10) std::snprintf(page.lines[3], sizeof page.lines[3], "LOW BAT");
    return page;
}

inline void drawBatteryBars(Adafruit_GFX& display, int fill, int rateFill) {
    constexpr uint16_t white = 1;
    display.drawRect(1, 17, 59, 14, white);
    display.drawRect(60, 21, 3, 6, white);
    if (fill > 0) display.fillRect(3, 19, fill, 10, white);
    display.drawRect(1, 1, 32, 14, white);
    display.drawRect(34, 1, 32, 14, white);
    if (rateFill < 0) display.fillRect(32 + rateFill, 3, -rateFill, 10, white);
    if (rateFill > 0) display.fillRect(35, 3, rateFill, 10, white);
}

inline void drawBatteryPage(Adafruit_GFX& display, const BatteryPage& page) {
    if (page.fill >= 0) drawBatteryBars(display, page.fill, page.rateFill);
    for (int row = 0; row < 4; ++row) {
        display.setCursor(page.fill >= 0 ? 68 : 0, row * 8);
        display.print(page.lines[row]);
    }
}

inline void statusHeader(char (&line)[22], const char* mode, const char* state,
                         bool batteryValid, float percent) {
    char battery[9];
    if (batteryValid) std::snprintf(battery, sizeof battery, "BAT %3.0f%%", std::clamp(percent, 0.0f, 100.0f));
    else std::snprintf(battery, sizeof battery, "BAT  --");
    std::snprintf(line, sizeof line, "%-6.6s %-5.5s %s", mode, state, battery);
}

inline void statusLinks(char (&line)[22], bool usbReady, const char* bleState) {
    std::snprintf(line, sizeof line, "USB %-4s BLE %s", usbReady ? "RDY" : "WAIT", bleState);
}

} // namespace MediBrickPanel
