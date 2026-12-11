#include "CalibrationSite.h"

#include <UUtzinger_Fusion.h>
#include <XYZgeomag.hpp>

bool validLocalGravity(double gravityMps2) {
    return gravityMps2 >= 9.0 && gravityMps2 <= 10.0;
}

bool CalibrationSite::valid() const {
    // WMM2025 covers decimal years 2025 through 2030 and ellipsoid heights from -1 to 850 km.
    return latitudeDeg >= -90.0f && latitudeDeg <= 90.0f &&
           longitudeDeg >= -180.0f && longitudeDeg <= 180.0f &&
           heightM >= -1000.0f && heightM <= 850000.0f &&
           decimalYear >= kModelEpoch && decimalYear <= kModelEpoch + 5.0f &&
           validLocalGravity(UUtzinger_Motion::gravityAt(latitudeDeg, heightM));
}

SiteReference evaluateCalibrationSite(const CalibrationSite& site) {
    const auto position = geomag::geodetic2ecef(site.latitudeDeg, site.longitudeDeg, site.heightM);
    const auto field = geomag::GeoMag(site.decimalYear, position, geomag::WMM2025);
    const auto elements = geomag::magField2Elements(field, site.latitudeDeg, site.longitudeDeg);
    constexpr float nanoteslaToMicrotesla = 0.001f;
    return {UUtzinger_Motion::gravityAt(site.latitudeDeg, site.heightM),
            elements.total * nanoteslaToMicrotesla, elements.north * nanoteslaToMicrotesla,
            elements.east * nanoteslaToMicrotesla, elements.down * nanoteslaToMicrotesla,
            elements.declination, elements.inclination};
}
