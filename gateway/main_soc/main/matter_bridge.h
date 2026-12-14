#pragma once
#include "network_fsm.h"

#ifdef __cplusplus
extern "C" {
#endif
esp_err_t bridge_start(void);
void bridge_report(const gateway_event_t *event, uint16_t interval);
void bridge_remove(uint64_t eui);
void bridge_tick(int64_t now);
void bridge_command_failed(const gateway_event_t *command);
#ifdef __cplusplus
}
#endif
