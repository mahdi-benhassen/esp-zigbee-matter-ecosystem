#include "matter_bridge.h"
#include "registry.h"
#include "project.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>

#define TAG "gateway"
static member_t slots[CONFIG_ZB_MAX_CHILDREN];
static const registry_t members = {slots, CONFIG_ZB_MAX_CHILDREN};
static nvs_handle_t storage;
static bool dirty;

static void save_members(void)
{
    if (!dirty) return;
    esp_err_t err = nvs_set_blob(storage, "members_v1", slots, sizeof(slots));
    if (!err) err = nvs_commit(storage);
    if (err) ESP_LOGE(TAG, "Membership save failed: %s", esp_err_to_name(err));
    else dirty = false;
}

static void process(gateway_event_t *e)
{
    if (e->type == COMMAND) {
        if (!member_find(members, e->eui) || gateway_send_command(e) != ESP_OK)
            bridge_command_failed(e);
        return;
    }
    if (e->type == DEVICE_LEAVE) {
        if (!e->eui || e->eui == UINT64_MAX) {
            for (unsigned i=0; i<members.capacity; ++i)
                if (e->address && slots[i].address == e->address) e->eui = slots[i].eui;
        }
        if (member_leave(members, e->eui)) {
            dirty = true;
            project_forget(e->eui);
            bridge_remove(e->eui);
            save_members();
        }
        return;
    }
    bool changed;
    member_t *m = member_join(members, e->eui, e->address, &changed);
    if (!m) {
        ESP_LOGW(TAG, "Invalid device or registry full");
        return;
    }
    dirty |= changed;
    if (e->type == DEVICE_JOIN) {
        ESP_LOGI(TAG, "Announce %016" PRIx64 " at %04x", m->eui, m->address);
    } else if (e->type == DATA_REPORT) {
        if (e->cluster == CL_PROJECT && e->attribute == ATTR_INTERVAL_SEC && e->endpoint == EP_STATUS) {
            dirty |= m->interval_sec != e->value.u16;
            m->interval_sec = e->value.u16;
        }
        uint8_t type = wire_type(e->cluster, e->attribute);
        double value = type == 0x39 ? (double)e->value.real : type == 0x29 ? (double)e->value.i16 :
                       type == 0x21 ? e->value.u16 : type == 0x10 ? e->value.boolean : e->value.count;
        ESP_LOGI(TAG, "%016" PRIx64 " EP%u %04x/%04x value=%.9g",
                 e->eui, e->endpoint, e->cluster, e->attribute, value);
        project_accept(e, m->interval_sec);
        bridge_report(e, m->interval_sec);
    }
    if (changed) save_members();
}

static void pairing_button(bool online)
{
#if CONFIG_PAIR_BUTTON_GPIO >= 0
    static int64_t pressed;
    static bool armed;
    if (gpio_get_level(CONFIG_PAIR_BUTTON_GPIO)) {
        armed = true;
        pressed = 0;
    } else if (armed && online) {
        int64_t now = esp_timer_get_time();
        if (!pressed) pressed = now;
        if (now - pressed >= 1500000) {
            armed = false;
            ESP_ERROR_CHECK_WITHOUT_ABORT(gateway_pair());
        }
    }
#endif
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nvs_flash_init_partition("zb_storage"));
    ESP_ERROR_CHECK(nvs_open("gateway", NVS_READWRITE, &storage));
    size_t size = sizeof(slots);
    esp_err_t err = nvs_get_blob(storage, "members_v1", slots, &size);
    if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_ERROR_CHECK(err);
        ESP_ERROR_CHECK(size == sizeof(slots) ? ESP_OK : ESP_ERR_INVALID_SIZE);
    }
#if CONFIG_PAIR_BUTTON_GPIO >= 0
    gpio_config_t button = {.pin_bit_mask=1ULL<<CONFIG_PAIR_BUTTON_GPIO,
        .mode=GPIO_MODE_INPUT, .pull_up_en=GPIO_PULLUP_ENABLE};
    ESP_ERROR_CHECK(gpio_config(&button));
#endif
    // ESP-Matter owns Wi-Fi, BLE provisioning and the default event loop.
    ESP_ERROR_CHECK(bridge_start());
    project_start();
    ESP_ERROR_CHECK(gateway_start());
    bool online = false;
    int64_t deadline = esp_timer_get_time() + 90000000;
    int64_t next_tick = 0;
    for (;;) {
        gateway_event_t event;
        if (gateway_receive(&event, 100)) {
            if (event.type == NET_READY) {
                online = true;
                ESP_LOGI(TAG, "Zigbee ready. Hold pairing button for 1.5 seconds to admit nodes.");
            } else if (event.type == NET_FAILED) {
                online = false;
                deadline = 0;
            } else process(&event);
        }
        int64_t now = esp_timer_get_time();
        if (!online && now >= deadline) {
            ESP_LOGE(TAG, "Coordinator unavailable. Retrying after backoff, preserving network state.");
            vTaskDelay(pdMS_TO_TICKS(15000));
            esp_restart();
        }
        pairing_button(online);
        if (now >= next_tick) {
            bridge_tick(now);
            save_members();
            next_tick = now + 1000000;
        }
    }
}
