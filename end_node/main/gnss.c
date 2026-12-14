#include "gnss.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static bool coordinate(const char *s, const char *hemisphere, bool lat, float *result)
{
    const char *point = strchr(s, '.');
    size_t digits = point ? (size_t)(point - s) : strlen(s);
    if (digits != (lat ? 4u : 5u) || strlen(hemisphere) != 1 ||
        !strchr(lat ? "NS" : "EW", *hemisphere)) return false;
    for (const char *p=s; *p; ++p)
        if ((*p < '0' || *p > '9') && p != point) return false;
    double raw = strtod(s, NULL);
    int degrees = (int)(raw / 100);
    double minutes = raw - 100 * degrees;
    double value = degrees + minutes / 60;
    if (minutes >= 60 || value > (lat ? 90 : 180)) return false;
    *result = (float)((*hemisphere == 'S' || *hemisphere == 'W') ? -value : value);
    return true;
}

bool parse_rmc(char *line, float *lat, float *lon)
{
    if (!line || !lat || !lon || *line != '$') return false;
    char *star = strchr(line, '*');
    if (!star || strlen(star+1) != 2 || strspn(star+1, "0123456789abcdefABCDEF") != 2) return false;
    unsigned checksum = 0;
    for (char *p = line+1; p < star; ++p) checksum ^= (unsigned char)*p;
    if (checksum != strtoul(star+1, NULL, 16)) return false;
    *star = 0;
    char *fields[7] = {line};
    for (int i = 1; i < 7; ++i) {
        char *comma = strchr(fields[i-1], ',');
        if (!comma) return false;
        *comma = 0;
        fields[i] = comma+1;
    }
    char *end = strchr(fields[6], ',');
    if (end) *end = 0;
    float a, b;
    if (strlen(line) != 6 || strcmp(line+3, "RMC") || strcmp(fields[2], "A") ||
        !coordinate(fields[3], fields[4], true, &a) ||
        !coordinate(fields[5], fields[6], false, &b)) return false;
    *lat = a;
    *lon = b;
    return true;
}
