#include "behaviors.h"
#include "settings.h"
#include "provisioning.h"
#include "sensor_registry.h"
#include "zcl_cluster_config.h"
#include "esp_zigbee.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#define TAG "node"
#define ONLINE BIT0
#define FAILED BIT1
#define OUTPUT_CHANGED BIT2
static EventGroupHandle_t events;

static bool signal_handler(const ezb_app_signal_t *signal)
{
    ezb_app_signal_type_t type = ezb_app_signal_get_type(signal);
    int err = 0;
    switch (type) {
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        err = ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);
        break;
    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case EZB_BDB_SIGNAL_DEVICE_REBOOT:
    case EZB_BDB_SIGNAL_STEERING: {
        const ezb_bdb_comm_status_t *status = ezb_app_signal_get_params(signal);
        if (!status || *status != EZB_BDB_STATUS_SUCCESS) err = 1;
        else if (type != EZB_BDB_SIGNAL_STEERING && ezb_bdb_is_factory_new())
            err = ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);
        else xEventGroupSetBits(events, ONLINE);
        break;
    }
    case EZB_ZDO_SIGNAL_LEAVE:
        err = 1;
        break;
    default: break;
    }
    if (err) {
        xEventGroupClearBits(events, ONLINE);
        xEventGroupSetBits(events, FAILED);
    }
    return true;
}

static void action(ezb_zcl_core_action_callback_id_t id, void *message)
{
    if (id != EZB_ZCL_CORE_SET_ATTR_VALUE_CB_ID || !message) return;
    ezb_zcl_set_attr_value_message_t *m = message;
    if (m->info.status || m->info.dst_ep != EP_OUTPUT || m->info.cluster_id != CL_SWITCH ||
        m->in.attribute.id || m->in.attribute.data.type != 0x10 || !m->in.attribute.data.value) return;
    uint8_t state = *(uint8_t *)m->in.attribute.data.value;
    if (state <= 1 && set_output(state)) xEventGroupSetBits(events, OUTPUT_CHANGED);
}

static void zigbee_task(void *arg)
{
    esp_zigbee_config_t cfg = {
        .device_config = {.device_type=EZB_NWK_DEVICE_TYPE_END_DEVICE,
            .zed_config={.ed_timeout=EZB_NWK_ED_TIMEOUT_128MIN, .keep_alive=3000}},
        .platform_config = {.storage_partition_name="zb_storage",
            .radio_config.radio_mode=ESP_ZIGBEE_RADIO_MODE_NATIVE},
    };
#if CONFIG_ECOSYSTEM_INSTALL_CODES
    cfg.device_config.install_code_policy = true;
#endif
    ESP_ERROR_CHECK(esp_zigbee_init(&cfg));
    ESP_ERROR_CHECK(load_install_codes());
#if CONFIG_POWER_ALWAYS_ON
    ezb_nwk_set_rx_on_when_idle(true);
#endif
    zcl_register_endpoints();
    ESP_ERROR_CHECK(ezb_app_signal_add_handler(signal_handler));
    ezb_zcl_core_action_handler_register(action);
    ESP_ERROR_CHECK(ezb_bdb_set_primary_channel_set(0x07fff800U));
    ESP_ERROR_CHECK(esp_zigbee_start(false));
    esp_zigbee_launch_mainloop();
    xEventGroupSetBits(events, FAILED);
    vTaskDelete(NULL);
}

static void report_cycle(uint16_t interval)
{
    bool ok = zcl_report(EP_STATUS, CL_PROJECT, ATTR_INTERVAL_SEC, (reading_t){.u16=interval});
    ok &= report_behaviors();
    ok &= zcl_report_samples();
    if (!ok) ESP_LOGW(TAG, "Incomplete reporting cycle");
    else ESP_LOGI(TAG, "All transmissions confirmed");
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nvs_flash_init_partition("zb_storage"));
    events = xEventGroupCreate();
    ESP_ERROR_CHECK(events ? ESP_OK : ESP_ERR_NO_MEM);
    board_init();
    esp_err_t err = sensor_registry_init();
    if (err != ESP_ERR_NOT_FOUND) ESP_ERROR_CHECK(err);
#if CONFIG_POWER_SLEEPY
    zcl_sample_all();
    sample_position();
    sensor_registry_sleep_all();

#endif
    ESP_ERROR_CHECK(xTaskCreate(zigbee_task, "zigbee", 8192, NULL, 5, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    EventBits_t result = xEventGroupWaitBits(events, ONLINE|FAILED, pdFALSE, pdFALSE, pdMS_TO_TICKS(45000));
#if CONFIG_POWER_SLEEPY
    uint16_t sleep_sec = seconds_setting("sleep_sec", CONFIG_SLEEP_DURATION_SEC, 5, 1800);
    if (result & ONLINE) report_cycle(sleep_sec);
    else ESP_LOGW(TAG, "Association failed, retrying on next wake");
    sensor_registry_deinit();
    board_power_off();
    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(sleep_sec * 1000000ULL));
    esp_deep_sleep_start();
#else
    uint16_t read_sec = seconds_setting("read_sec", CONFIG_SENSOR_READ_INTERVAL_SEC, 5, 3600);
    uint16_t report_sec = seconds_setting("report_sec", CONFIG_SENSOR_REPORT_INTERVAL_SEC, 10, 3600);
    if (read_sec > report_sec) read_sec = report_sec;
    int64_t next_read=0, next_report=0;
    while ((result & ONLINE) && !(result & FAILED)) {
        int64_t now = esp_timer_get_time();
        if (result & OUTPUT_CHANGED) report_output();
        if (now >= next_read) {
            zcl_sample_all();
            next_read = now + read_sec * 1000000LL;
        }
        if (now >= next_report) {
            sample_position();
            report_cycle(report_sec);
            next_report = now + report_sec * 1000000LL;
        }
        result = xEventGroupWaitBits(events, FAILED|OUTPUT_CHANGED, pdTRUE, pdFALSE, pdMS_TO_TICKS(250));
    }
    ESP_LOGW(TAG, "Association lost, retrying in 15 seconds");
    vTaskDelay(pdMS_TO_TICKS(15000));
    esp_restart();
#endif
}
