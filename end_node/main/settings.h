#pragma once
#include "nvs.h"
#include "esp_log.h"

// Optional NVS overrides for individual installations. Read once per boot.
static inline uint16_t seconds_setting(const char *key, uint16_t fallback, uint16_t min, uint16_t max)
{
    nvs_handle_t h;
    if (nvs_open("profile_v1", NVS_READONLY, &h) != ESP_OK) return fallback;
    uint16_t seconds = 0;
    esp_err_t err = nvs_get_u16(h, key, &seconds);
    nvs_close(h);
    if (!err && seconds >= min && seconds <= max) return seconds;
    if (err != ESP_ERR_NVS_NOT_FOUND) ESP_LOGW("settings", "Invalid %s, using profile default", key);
    return fallback;
}
