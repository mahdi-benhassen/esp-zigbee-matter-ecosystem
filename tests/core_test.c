#include "registry.h"
#include "threshold.h"
#include "ecosystem.h"
#include "gnss.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void registry_test(void)
{
    member_t slots[3] = {0};
    registry_t r = {slots, 3};
    bool changed;
    assert(!member_join(r, 0, 2, &changed));
    for (unsigned i = 1; i <= 3; i++)
        assert(member_join(r, i, i+10, &changed) && changed);
    assert(!member_join(r, 4, 14, &changed));
    assert(member_leave(r, 2));
    assert(!member_find(r, 2));
    assert(member_find(r, 3) == slots+2);
    member_t *m = member_join(r, 3, 22, &changed);
    assert(changed && m == slots+2 && m->address == 22);
    m->interval_sec = 900;
    assert(member_join(r, 3, 22, &changed) == m && !changed);
    assert(member_join(r, 4, 11, &changed) == slots+1);
    assert(!slots[0].address && slots[0].eui == 1);
    assert(is_fresh(905000000, 1000000, m->interval_sec));
    assert(!is_fresh(2000000000, 1000000, m->interval_sec));
    assert(!is_fresh(500, 0, 60));
    assert(!is_fresh(500, 501, 60));
}

static void encoding_test(void)
{
    reading_t v;
    assert(encode_measurement(CL_TEMP, 0, -5.25f, &v) && v.i16 == -525);
    assert(encode_measurement(CL_HUMIDITY, 0, 50.25f, &v) && v.u16 == 5025);
    assert(!encode_measurement(CL_HUMIDITY, 0, 101, &v));
    assert(encode_measurement(CL_PRESSURE, 0, 1013.25f, &v) && v.i16 == 1013);
    assert(encode_measurement(CL_LIGHT, 0, 1000, &v) && v.u16 == 30001);
    assert(encode_measurement(CL_CO2, 0, 500, &v) && fabsf(v.real - 0.0005f) < 1e-8f);
    assert(encode_measurement(CL_PROJECT, ATTR_NH3_PPM, 12, &v) && v.real == 12);
    assert(!wire_type(CL_CO2, ATTR_NH3_PPM));
    assert(!encode_measurement(CL_PROJECT, ATTR_WEIGHT_KG, -1, &v));
    assert(!encode_measurement(CL_TEMP, 0, NAN, &v));
    assert(!reading_valid(CL_SWITCH, 0, (reading_t){.boolean=2}));
    assert(!reading_valid(CL_PROJECT, ATTR_INTERVAL_SEC, (reading_t){.u16=0}));
}

static bool rmc(const char *body, float *lat, float *lon)
{
    unsigned sum = 0;
    for (const char *p=body; *p; ++p) sum ^= (unsigned char)*p;
    char buf[100];
    snprintf(buf, sizeof(buf), "$%s*%02X", body, sum);
    return parse_rmc(buf, lat, lon);
}

static void gnss_test(void)
{
    float a, b;
    assert(rmc("GNRMC,123519,A,4807.038,N,01131.000,E,", &a, &b));
    assert(fabsf(a-48.1173f)<1e-5f && fabsf(b-11.516667f)<1e-5f);
    assert(rmc("GPRMC,123519,A,3300.000,S,12000.000,W,", &a, &b));
    assert(a == -33 && b == -120);
    assert(!rmc("GPRMC,123519,V,3300.000,S,12000.000,W,", &a, &b));
    assert(!rmc("GPRMC,123519,A,3360.000,S,12000.000,W,", &a, &b));
    assert(!rmc("GPRMC,123519,A,,S,12000.000,W,", &a, &b));
    char bad[] = "$GPRMC,123519,A,3300.000,S,12000.000,W,*FF";
    assert(!parse_rmc(bad, &a, &b));
    assert(a == -33 && b == -120);
}

int main(void)
{
    temperature_rule_t rule = {.source=1, .output=2, .endpoint=3, .low=2200, .high=2500};
    bool on;
    assert(!indicator_change(&rule, 2400, false, &on));
    assert(indicator_change(&rule, 2500, false, &on) && on);
    assert(!indicator_change(&rule, 2600, true, &on));
    assert(indicator_change(&rule, 2200, true, &on) && !on);
    rule.low=rule.high;
    assert(!indicator_change(&rule, 2700, false, &on));
    registry_test();
    encoding_test();
    gnss_test();
    puts("Indicator, registry, wire format and GNSS tests passed");
    return 0;
}
