#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

// Zigbee HA profile. Never renumber an endpoint on a deployed board.
enum {
    EP_STATUS = 1, EP_ROOT = 2, EP_SHT4X = 3, EP_SHT30 = 4, EP_AHT20 = 5,
    EP_BME280 = 6, EP_INTERNAL = 7, EP_DHT22 = 8, EP_BH1750 = 9, EP_VEML7700 = 10,
    EP_SCD41 = 11, EP_NH3 = 12, EP_SOIL = 13, EP_RANGE = 14, EP_WEIGHT = 15,
    EP_SIMULATION = 16, EP_OUTPUT = 20, EP_COUNTER = 21, EP_POSITION = 22,
    EP_COORDINATOR = 100,
};
enum {
    CL_SWITCH = 0x0006, CL_LIGHT = 0x0400, CL_TEMP = 0x0402, CL_PRESSURE = 0x0403,
    CL_HUMIDITY = 0x0405, CL_CO2 = 0x040d, CL_PROJECT = 0xfc10,
};
enum {
    ATTR_INTERVAL_SEC = 1, ATTR_SOIL_PERCENT, ATTR_NH3_PPM, ATTR_DISTANCE_CM,
    ATTR_WEIGHT_KG, ATTR_COUNT, ATTR_FIX, ATTR_LATITUDE, ATTR_LONGITUDE
};
typedef union {
    int16_t i16;
    uint16_t u16;
    uint8_t boolean;
    float real;
    uint32_t count;
} reading_t;

static inline uint8_t wire_type(uint16_t cluster, uint16_t attr)
{
    if (cluster == CL_PROJECT) {
        switch (attr) {
        case ATTR_INTERVAL_SEC: return 0x21;
        case ATTR_COUNT: return 0x23;
        case ATTR_FIX: return 0x10;
        case ATTR_SOIL_PERCENT: case ATTR_NH3_PPM: case ATTR_DISTANCE_CM:
        case ATTR_WEIGHT_KG: case ATTR_LATITUDE: case ATTR_LONGITUDE: return 0x39;
        default: return 0;
        }
    }
    if (attr != 0) return 0;
    switch (cluster) {
    case CL_SWITCH: return 0x10;
    case CL_TEMP: case CL_PRESSURE: return 0x29;
    case CL_LIGHT: case CL_HUMIDITY: return 0x21;
    case CL_CO2: return 0x39;
    default: return 0;
    }
}

static inline bool reading_valid(uint16_t cluster, uint16_t attr, reading_t v)
{
    switch (wire_type(cluster, attr)) {
    case 0x10: return v.boolean <= 1;
    case 0x21:
        if (cluster == CL_PROJECT) return v.u16 >= 5 && v.u16 <= 3600;
        return cluster == CL_HUMIDITY ? v.u16 <= 10000 : v.u16 != UINT16_MAX;
    case 0x29: return cluster == CL_TEMP ? v.i16 >= -27315 : v.i16 != INT16_MIN;
    case 0x23: return true;
    case 0x39:
        if (!isfinite(v.real)) return false;
        if (cluster == CL_CO2) return v.real >= 0 && v.real <= 1;
        if (attr == ATTR_LATITUDE) return fabsf(v.real) <= 90;
        if (attr == ATTR_LONGITUDE) return fabsf(v.real) <= 180;
        if (attr == ATTR_SOIL_PERCENT) return v.real >= 0 && v.real <= 100;
        return v.real >= 0;
    default: return false;
    }
}

static inline bool encode_measurement(uint16_t cluster, uint16_t attr, float raw, reading_t *out)
{
    if (!isfinite(raw)) return false;
    *out = (reading_t){0};
    switch (cluster) {
    case CL_TEMP:
        if (raw < -273.15f || raw > 327.67f) return false;
        out->i16 = lroundf(raw * 100); break;
    case CL_HUMIDITY:
        if (raw < 0 || raw > 100) return false;
        out->u16 = lroundf(raw * 100); break;
    case CL_PRESSURE:
        if (raw < 0 || raw > 32767) return false;
        out->i16 = lroundf(raw); break; // hPa = 10 Pa units
    case CL_LIGHT:
        if (raw < 0 || raw > 3576000) return false;
        out->u16 = raw == 0 ? 0 : lroundf(10000 * log10f(fmaxf(1, raw))) + 1;
        break;
    case CL_CO2: out->real = raw * 1e-6f; break;
    case CL_PROJECT: out->real = raw; break;
    default: return false;
    }
    return reading_valid(cluster, attr, *out);
}
