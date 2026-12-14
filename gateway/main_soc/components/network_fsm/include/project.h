#pragma once
#include "network_fsm.h"
#include "esp_event.h"

#ifdef __cplusplus
extern "C" {
#endif
// Receivers get a copy of gateway_event_t on the default ESP event loop.
ESP_EVENT_DECLARE_BASE(ECOSYSTEM_EVENTS);
void project_start(void);
void project_accept(const gateway_event_t *event, uint16_t interval);
void project_forget(uint64_t eui);
esp_err_t project_latest(uint64_t eui, uint8_t ep, uint16_t cluster, uint16_t attr, gateway_event_t *sample);
#ifdef __cplusplus
}
#endif
