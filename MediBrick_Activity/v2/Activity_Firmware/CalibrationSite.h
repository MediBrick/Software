#pragma once

struct CalibrationSite {
    static constexpr float kModelEpoch = 2025.0f;
    float latitudeDeg = 0.0f;
    float longitudeDeg = 0.0f;
    float heightM = 0.0f;  // WGS-84 ellipsoid height.
    float decimalYear = 0.0f;

    bool configured() const { return decimalYear != 0.0f; }
    bool valid() const;
};

struct SiteReference {
    float gravityMps2;
    float magneticUt;
    float northUt;
    float eastUt;
    float downUt;
    float declinationDeg;
    float inclinationDeg;
};

SiteReference evaluateCalibrationSite(const CalibrationSite& site);
bool validLocalGravity(double gravityMps2);
