#pragma once
#include "esp_zigbee.h"
#include "nvs.h"
#include <string.h>

// Manufacturing records are provisioned locally, never baked into shared firmware.
// A missing record in strict mode must prevent commissioning.
static inline esp_err_t load_install_codes(void)
{
#if CONFIG_ECOSYSTEM_INSTALL_CODES
    nvs_handle_t store;
    esp_err_t err = nvs_open("provision", NVS_READONLY, &store);
    if (err) return err;
#if CONFIG_ZB_ZCZR
    uint8_t records[CONFIG_ZB_MAX_CHILDREN * 26];
    size_t n = sizeof(records);
    err = nvs_get_blob(store, "joiners", records, &n);
    if (!err && (!n || n % 26)) err = ESP_ERR_INVALID_SIZE;
    if (!err && ezb_secur_set_ic_required(true)) err = ESP_FAIL;
    for (size_t i = 0; !err && i < n; i += 26) {
        ezb_extaddr_t eui = {0};
        memcpy(&eui.u64, records+i, 8);
        if (!eui.u64 || eui.u64 == UINT64_MAX ||
            ezb_secur_ic_add(&eui, EZB_SECUR_IC_TYPE_128, records+i+8)) err = ESP_FAIL;
    }
#else
    uint8_t code[18];
    size_t n = sizeof(code);
    err = nvs_get_blob(store, "install_code", code, &n);
    if (!err && n != sizeof(code)) err = ESP_ERR_INVALID_SIZE;
    if (!err && ezb_secur_ic_set(EZB_SECUR_IC_TYPE_128, code)) err = ESP_FAIL;
#endif
    nvs_close(store);
    return err;
#else
    return ESP_OK;
#endif
}
