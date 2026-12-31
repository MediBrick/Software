#pragma once

#include <Arduino.h>

struct AfePanelView {
    char lines[4][22]{};
    bool batteryPage = false;
};

struct AfePanelStatus {
    float voltage = 0;
    float percent = 0;
    float rate = 0;
    uint32_t batteryMs = 0;
    uint32_t frameBytes = 0;
    uint32_t maxGaugeUs = 0;
    uint32_t maxOledUs = 0;
    uint32_t gaugeErrors = 0;
    uint32_t oledErrors = 0;
    uint32_t activeHz = 0;
    uint32_t recovered = 0;
    bool fresh = false;
    bool hadBattery = false;
    bool gauge = false;
    bool oled = false;
    bool stopped = true;
    bool sleepAcknowledged = false;
    bool busClosed = true;
    bool restartOk = false;
};

bool startAfePanel();
void setAfePanelView(const AfePanelView& view);
void configureAfePanel(uint32_t hz, bool oledOn, uint8_t contrast, bool restart = false);
void stopAfePanel();
AfePanelStatus afePanelStatus();
