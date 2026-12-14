#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint64_t source, output;
    uint8_t endpoint;
    int16_t low, high; // hundredths of a degree Celsius
} temperature_rule_t;

static inline bool rule_valid(const temperature_rule_t *r)
{
    return r->source && r->output && r->source != UINT64_MAX && r->output != UINT64_MAX &&
           r->endpoint && r->endpoint <= 240 && r->low >= -27315 && r->low < r->high;
}

// Only drive a known, fresh indicator. Use two thresholds to avoid chattering.
static inline bool indicator_change(const temperature_rule_t *r, int16_t temperature,
                                    bool current, bool *requested)
{
    if (!rule_valid(r) || temperature < -27315) return false;
    if (temperature >= r->high) *requested = true;
    else if (temperature <= r->low) *requested = false;
    else return false;
    return current != *requested;
}
