#pragma once
#include "ecosystem.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { NET_READY, NET_FAILED, DEVICE_JOIN, DEVICE_LEAVE, DATA_REPORT, COMMAND } event_type_t;
typedef struct {
    event_type_t type;
    uint64_t eui;
    uint16_t address;
    uint8_t endpoint;
    uint16_t cluster;
    uint16_t attribute;
    reading_t value;
    int64_t timestamp_us;
} gateway_event_t;

esp_err_t gateway_start(void);
bool gateway_receive(gateway_event_t *event, uint32_t timeout_ms);
esp_err_t gateway_pair(void);
esp_err_t gateway_enqueue_command(uint64_t eui, uint8_t ep, bool on);
esp_err_t gateway_send_command(const gateway_event_t *command);

#ifdef __cplusplus
}
#endif
