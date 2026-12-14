#include "network_fsm.h"
#include "esp_zigbee.h"
#include "provisioning.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <string.h>

#define TAG "coordinator"
#define CLIENT EZB_ZCL_CLUSTER_CLIENT
static QueueHandle_t inbox;

static bool publish(gateway_event_t event)
{
    event.timestamp_us = esp_timer_get_time();
    if (xQueueSend(inbox, &event, 0) == pdTRUE) return true;
    ESP_LOGW(TAG, "Gateway queue full, lost event %d", event.type);
    return false;
}

bool gateway_receive(gateway_event_t *event, uint32_t timeout_ms)
{
    return xQueueReceive(inbox, event, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static bool signal_handler(const ezb_app_signal_t *signal)
{
    ezb_app_signal_type_t type = ezb_app_signal_get_type(signal);
    const void *params = ezb_app_signal_get_params(signal);
    int err = 0;
    switch (type) {
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        err = ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);
        break;
    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case EZB_BDB_SIGNAL_DEVICE_REBOOT:
    case EZB_BDB_SIGNAL_FORMATION:
        if (!params || *(const ezb_bdb_comm_status_t *)params != EZB_BDB_STATUS_SUCCESS) err = 1;
        else if (type != EZB_BDB_SIGNAL_FORMATION && ezb_bdb_is_factory_new())
            err = ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_FORMATION);
        else {
            ezb_bdb_close_network();
            publish((gateway_event_t){.type=NET_READY});
        }
        break;
    case EZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        const ezb_zdo_signal_device_annce_params_t *p = params;
        if (p) publish((gateway_event_t){.type=DEVICE_JOIN, .address=p->short_addr, .eui=p->device_addr.u64});
        break;
    }
    case EZB_ZDO_SIGNAL_LEAVE_INDICATION: {
        const ezb_zdo_signal_leave_indication_params_t *p = params;
        if (p && p->leave_type == EZB_ZDO_LEAVE_TYPE_RESET)
            publish((gateway_event_t){.type=DEVICE_LEAVE, .address=p->short_addr, .eui=p->device_addr.u64});
        break;
    }
    case EZB_NWK_SIGNAL_PERMIT_JOIN_STATUS:
        if (params) ESP_LOGI(TAG, "Joining window %u s", *(const uint8_t *)params);
        break;
    default: break;
    }
    if (err) publish((gateway_event_t){.type=NET_FAILED});
    return true;
}

static void reports(ezb_zcl_core_action_callback_id_t id, void *message)
{
    if (id != EZB_ZCL_CORE_REPORT_ATTR_CB_ID || !message) return;
    ezb_zcl_cmd_report_attr_message_t *report = message;
    const ezb_zcl_cmd_hdr_t *h = report->in.header;
    if (report->info.status || !h || h->dst_ep != EP_COORDINATOR ||
        h->src_addr.addr_mode != EZB_ADDR_MODE_SHORT || !h->src_ep) return;
    uint16_t address = h->src_addr.u.short_addr;
    ezb_extaddr_t ieee = {0};
    if (ezb_address_extended_by_short(address, &ieee) != EZB_ERR_NONE) {
        ESP_LOGW(TAG, "Unknown source %04x", address);
        return;
    }
    for (const ezb_zcl_report_attr_variable_t *v=report->in.variables; v; v=v->next) {
        uint8_t type = wire_type(h->cluster_id, v->attr_id);
        if (!type || type != v->attr_type || !v->attr_value) continue;
        gateway_event_t e = {.type=DATA_REPORT, .eui=ieee.u64, .address=address, .endpoint=h->src_ep,
            .cluster=h->cluster_id, .attribute=v->attr_id};
        size_t size = type == 0x10 ? 1 : (type == 0x23 || type == 0x39 ? 4 : 2);
        memcpy(&e.value, v->attr_value, size);
        if (reading_valid(e.cluster, e.attribute, e.value)) publish(e);
    }
}

static esp_err_t register_client(void)
{
    ezb_af_device_desc_t device = ezb_af_create_device_desc();
    ezb_af_ep_config_t cfg = {.ep_id=EP_COORDINATOR, .app_profile_id=EZB_AF_HA_PROFILE_ID, .app_device_id=0x0050};
    ezb_af_ep_desc_t ep = ezb_af_create_endpoint_desc(&cfg);
    if (!ep || !device) return ESP_ERR_NO_MEM;
    ezb_zcl_custom_cluster_config_t project = {.cluster_id=CL_PROJECT};
    ezb_zcl_basic_cluster_server_config_t basic = {
        .zcl_version=EZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE, .power_source=EZB_ZCL_BASIC_POWER_SOURCE_SINGLE_PHASE_MAINS};
    ezb_zcl_identify_cluster_server_config_t identify = {0};
    ezb_zcl_cluster_desc_t clusters[] = {
        ezb_zcl_basic_create_cluster_desc(&basic, EZB_ZCL_CLUSTER_SERVER),
        ezb_zcl_identify_create_cluster_desc(&identify, EZB_ZCL_CLUSTER_SERVER),
        ezb_zcl_on_off_create_cluster_desc(NULL, CLIENT),
        ezb_zcl_temperature_measurement_create_cluster_desc(NULL, CLIENT),
        ezb_zcl_rel_humidity_measurement_create_cluster_desc(NULL, CLIENT),
        ezb_zcl_illuminance_measurement_create_cluster_desc(NULL, CLIENT),
        ezb_zcl_pressure_measurement_create_cluster_desc(NULL, CLIENT),
        ezb_zcl_carbon_dioxide_measurement_create_cluster_desc(NULL, CLIENT),
        ezb_zcl_custom_create_cluster_desc(&project, CLIENT),
    };
    for (size_t i=0; i<sizeof(clusters)/sizeof(*clusters); ++i)
        if (!clusters[i] || ezb_af_endpoint_add_cluster_desc(ep, clusters[i])) return ESP_FAIL;
    if (ezb_af_device_add_endpoint_desc(device, ep) || ezb_af_device_desc_register(device)) return ESP_FAIL;
    ezb_zcl_core_action_handler_register(reports);
    return ESP_OK;
}

static void coordinator(void *arg)
{
#if CONFIG_RCP_RESET_GPIO >= 0
    gpio_set_direction(CONFIG_RCP_RESET_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(CONFIG_RCP_RESET_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(CONFIG_RCP_RESET_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(500));
#endif
    esp_zigbee_config_t cfg = {
        .device_config={.device_type=EZB_NWK_DEVICE_TYPE_COORDINATOR,
            .zczr_config.max_children=CONFIG_ZB_MAX_CHILDREN},
        .platform_config={.storage_partition_name="zb_storage", .radio_config={
            .radio_mode=ESP_ZIGBEE_RADIO_MODE_UART_RCP,
            .radio_uart_config={.port=CONFIG_ZB_UART_PORT, .rx_pin=CONFIG_ZB_UART_RX_PIN, .tx_pin=CONFIG_ZB_UART_TX_PIN,
                .uart_config={.baud_rate=CONFIG_ZB_UART_BAUDRATE, .data_bits=UART_DATA_8_BITS,
                    .stop_bits=UART_STOP_BITS_1, .parity=UART_PARITY_DISABLE, .source_clk=UART_SCLK_DEFAULT}}}},
    };
#if CONFIG_ECOSYSTEM_INSTALL_CODES
    cfg.device_config.install_code_policy = true;
#endif
    if (esp_zigbee_init(&cfg) == ESP_OK) {
        if (load_install_codes() == ESP_OK && !ezb_bdb_set_primary_channel_set(1U << CONFIG_ZB_CHANNEL) &&
            !ezb_app_signal_add_handler(signal_handler) && register_client() == ESP_OK &&
            esp_zigbee_start(false) == ESP_OK) esp_zigbee_launch_mainloop();
        esp_zigbee_deinit();
    }
    publish((gateway_event_t){.type=NET_FAILED});
    vTaskDelete(NULL);
}

esp_err_t gateway_start(void)
{
    inbox = xQueueCreate(48, sizeof(gateway_event_t));
    if (!inbox) return ESP_ERR_NO_MEM;
    return xTaskCreate(coordinator, "coordinator", 8192, NULL, 5, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t gateway_pair(void)
{
    if (!esp_zigbee_lock_acquire(pdMS_TO_TICKS(500))) return ESP_ERR_TIMEOUT;
    int err = ezb_bdb_open_network(60);
    esp_zigbee_lock_release();
    return err ? ESP_FAIL : ESP_OK;
}

esp_err_t gateway_enqueue_command(uint64_t eui, uint8_t ep, bool on)
{
    if (!inbox) return ESP_ERR_INVALID_STATE;
    return publish((gateway_event_t){.type=COMMAND, .eui=eui, .endpoint=ep,
        .cluster=CL_SWITCH, .value.boolean=on}) ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t gateway_send_command(const gateway_event_t *e)
{
    if (esp_timer_get_time() - e->timestamp_us > 3000000) return ESP_ERR_TIMEOUT;
    if (!esp_zigbee_lock_acquire(pdMS_TO_TICKS(500))) return ESP_ERR_TIMEOUT;
    ezb_extaddr_t ieee = {.u64=e->eui};
    uint16_t address;
    int err = ezb_address_short_by_extended(&ieee, &address);
    if (!err) {
        ezb_zcl_on_off_cmd_t cmd = {.cmd_ctrl={
            .dst_addr={.addr_mode=EZB_ADDR_MODE_SHORT, .u.short_addr=address},
            .dst_ep=e->endpoint, .src_ep=EP_COORDINATOR}};
        err = e->value.boolean ? ezb_zcl_on_off_on_cmd_req(&cmd) : ezb_zcl_on_off_off_cmd_req(&cmd);
    }
    esp_zigbee_lock_release();
    return err ? ESP_FAIL : ESP_OK;
}
