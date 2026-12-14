#pragma once
#include "ecosystem.h"
#include "esp_err.h"

void zcl_register_endpoints(void);
void zcl_sample_all(void);
bool zcl_report_samples(void);
bool zcl_report(uint8_t ep, uint16_t cluster, uint16_t attr, reading_t value);
