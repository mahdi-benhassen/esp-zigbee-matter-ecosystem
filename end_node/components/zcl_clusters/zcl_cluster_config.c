#include "zcl_cluster_config.h"
#include "sensor_registry.h"
#include "esp_zigbee.h"
#include "esp_log.h"
#include "freertos/queue.h"
#include <stddef.h>

#define TAG "node.zcl"
#define SERVER EZB_ZCL_CLUSTER_SERVER
static ezb_af_device_desc_t device;
static QueueHandle_t confirms;
static sensor_data_t samples[16];

typedef struct {
    uint32_t cap;
    uint16_t cluster, attr;
    size_t offset;
} channel_t;

#define CHANNEL(cap, cl, attr, field) {cap, cl, attr, offsetof(sensor_data_t, field)}
static const channel_t channels[] = {
    CHANNEL(CAP_TEMPERATURE, CL_TEMP, 0, temperature),
    CHANNEL(CAP_SOIL_TEMP, CL_TEMP, 0, soil_temp),
    CHANNEL(CAP_HUMIDITY, CL_HUMIDITY, 0, humidity),
    CHANNEL(CAP_PRESSURE, CL_PRESSURE, 0, pressure),
    CHANNEL(CAP_ILLUMINANCE, CL_LIGHT, 0, illuminance),
    CHANNEL(CAP_CO2, CL_CO2, 0, co2),
    CHANNEL(CAP_SOIL_MOISTURE, CL_PROJECT, ATTR_SOIL_PERCENT, soil_moisture),
    CHANNEL(CAP_NH3, CL_PROJECT, ATTR_NH3_PPM, nh3),
    CHANNEL(CAP_DISTANCE, CL_PROJECT, ATTR_DISTANCE_CM, distance),
    CHANNEL(CAP_WEIGHT, CL_PROJECT, ATTR_WEIGHT_KG, weight),
};

static void add(ezb_af_ep_desc_t ep, ezb_zcl_cluster_desc_t cluster)
{
    ESP_ERROR_CHECK(cluster ? ezb_af_endpoint_add_cluster_desc(ep, cluster) : ESP_ERR_NO_MEM);
}

static ezb_af_ep_desc_t endpoint(uint8_t id, uint16_t type)
{
    ezb_af_ep_config_t cfg = {.ep_id=id, .app_profile_id=EZB_AF_HA_PROFILE_ID, .app_device_id=type};
    ezb_af_ep_desc_t ep = ezb_af_create_endpoint_desc(&cfg);
    ESP_ERROR_CHECK(ep ? ESP_OK : ESP_ERR_NO_MEM);
    ezb_zcl_basic_cluster_server_config_t basic = {
        .zcl_version = EZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
#if CONFIG_POWER_SLEEPY
        .power_source = EZB_ZCL_BASIC_POWER_SOURCE_BATTERY,
#else
        .power_source = EZB_ZCL_BASIC_POWER_SOURCE_SINGLE_PHASE_MAINS,
#endif
    };
    add(ep, ezb_zcl_basic_create_cluster_desc(&basic, SERVER));
    ezb_zcl_identify_cluster_server_config_t identify = {0};
    add(ep, ezb_zcl_identify_create_cluster_desc(&identify, SERVER));
    return ep;
}

static void project_attrs(ezb_af_ep_desc_t ep, uint16_t first, uint16_t last)
{
    ezb_zcl_custom_cluster_config_t cfg = {.cluster_id=CL_PROJECT};
    ezb_zcl_cluster_desc_t cluster = ezb_zcl_custom_create_cluster_desc(&cfg, SERVER);
    ESP_ERROR_CHECK(cluster ? ESP_OK : ESP_ERR_NO_MEM);
    for (uint16_t attr = first; attr <= last; ++attr) {
        reading_t initial = {0};
        ESP_ERROR_CHECK(ezb_zcl_custom_cluster_desc_add_attr(cluster, attr, wire_type(CL_PROJECT, attr),
            EZB_ZCL_ATTR_ACCESS_READ | EZB_ZCL_ATTR_ACCESS_REPORTING, &initial));
    }
    add(ep, cluster);
}

static void register_sensor(uint8_t index)
{
    const sensor_info_t *info;
    ESP_ERROR_CHECK(sensor_registry_get_sensor(index, &info, NULL));
    uint32_t caps = info->capabilities;
    ezb_af_ep_desc_t ep = endpoint(sensor_registry_endpoint(index),
        caps & (CAP_TEMPERATURE | CAP_SOIL_TEMP) ? 0x0302 : (caps & CAP_ILLUMINANCE ? 0x0106 : 0x000c));
    if (caps & (CAP_TEMPERATURE | CAP_SOIL_TEMP)) {
        ezb_zcl_temperature_measurement_cluster_server_config_t c = {INT16_MIN, -5500, 15000};
        add(ep, ezb_zcl_temperature_measurement_create_cluster_desc(&c, SERVER));
    }
    if (caps & CAP_HUMIDITY) {
        ezb_zcl_rel_humidity_measurement_cluster_server_config_t c = {UINT16_MAX, 0, 10000};
        add(ep, ezb_zcl_rel_humidity_measurement_create_cluster_desc(&c, SERVER));
    }
    if (caps & CAP_PRESSURE) {
        ezb_zcl_pressure_measurement_cluster_server_config_t c = {INT16_MIN, 0, 2000};
        add(ep, ezb_zcl_pressure_measurement_create_cluster_desc(&c, SERVER));
    }
    if (caps & CAP_ILLUMINANCE) {
        ezb_zcl_illuminance_measurement_cluster_server_config_t c = {UINT16_MAX, 1, 65534};
        add(ep, ezb_zcl_illuminance_measurement_create_cluster_desc(&c, SERVER));
    }
    if (caps & CAP_CO2) {
        ezb_zcl_carbon_dioxide_measurement_cluster_server_config_t c = {NAN, 0, 1};
        add(ep, ezb_zcl_carbon_dioxide_measurement_create_cluster_desc(&c, SERVER));
    }
    for (size_t j=0; j<sizeof(channels)/sizeof(*channels); ++j) {
        const channel_t *ch = &channels[j];
        if (ch->cluster == CL_PROJECT && (caps & ch->cap)) project_attrs(ep, ch->attr, ch->attr);
    }
    ESP_ERROR_CHECK(ezb_af_device_add_endpoint_desc(device, ep));
}

void zcl_register_endpoints(void)
{
    confirms = xQueueCreate(8, sizeof(uint32_t));
    device = ezb_af_create_device_desc();
    ESP_ERROR_CHECK(confirms && device ? ESP_OK : ESP_ERR_NO_MEM);
    ezb_af_ep_desc_t ep = endpoint(EP_STATUS, 0x000c);
    project_attrs(ep, ATTR_INTERVAL_SEC, ATTR_INTERVAL_SEC);
    ESP_ERROR_CHECK(ezb_af_device_add_endpoint_desc(device, ep));
    for (uint8_t i=0; i<sensor_registry_get_count(); ++i) register_sensor(i);
#if CONFIG_NODE_OUTPUT
    ep = endpoint(EP_OUTPUT, 0x0100);
    ezb_zcl_on_off_cluster_server_config_t sw = {0};
    add(ep, ezb_zcl_on_off_create_cluster_desc(&sw, SERVER));
    ESP_ERROR_CHECK(ezb_af_device_add_endpoint_desc(device, ep));
#endif
#if CONFIG_NODE_CAPTURE
    ep = endpoint(EP_COUNTER, 0x000c);
    project_attrs(ep, ATTR_COUNT, ATTR_COUNT);
    ESP_ERROR_CHECK(ezb_af_device_add_endpoint_desc(device, ep));
#endif
#if CONFIG_NODE_GNSS
    ep = endpoint(EP_POSITION, 0x000c);
    project_attrs(ep, ATTR_FIX, ATTR_LONGITUDE);
    ESP_ERROR_CHECK(ezb_af_device_add_endpoint_desc(device, ep));
#endif
    ESP_ERROR_CHECK(ezb_af_device_desc_register(device));
}

static void confirmed(ezb_af_user_cnf_t *result, void *ctx)
{
    uint32_t token = (uintptr_t)ctx | (result && !result->status ? 0 : 1);
    xQueueSend(confirms, &token, 0);
}

// Only the sampling task sends reports. Ignore late confirmations from previous requests.
bool zcl_report(uint8_t ep, uint16_t cluster, uint16_t attr, reading_t value)
{
    static uint32_t sequence;
    if (!reading_valid(cluster, attr, value)) return false;
    uint32_t token = (++sequence << 1);
    ezb_zcl_report_attr_cmd_t cmd = {
        .cmd_ctrl = {
            .dst_addr = {.addr_mode=EZB_ADDR_MODE_SHORT, .u.short_addr=0},
            .dst_ep=EP_COORDINATOR, .src_ep=ep, .cluster_id=cluster,
            .fc.direction=EZB_ZCL_CMD_DIRECTION_TO_CLI,
            .cnf_ctx={.cb=confirmed, .user_ctx=(void *)(uintptr_t)token},
        },
        .payload.attr_id=attr,
    };
    if (!esp_zigbee_lock_acquire(pdMS_TO_TICKS(1000))) return false;
    int err = ezb_zcl_set_attr_value(ep, cluster, SERVER, attr, EZB_ZCL_STD_MANUF_CODE, (uint8_t *)&value, false);
    if (!err) err = ezb_zcl_report_attr_cmd_req(&cmd);
    esp_zigbee_lock_release();
    uint32_t reply;
    TickType_t start = xTaskGetTickCount(), timeout = pdMS_TO_TICKS(2500);
    while (!err) {
        TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= timeout || !xQueueReceive(confirms, &reply, timeout - elapsed)) break;
        if ((reply & ~1U) != token) continue;
        if (reply == token) return true;
        break;
    }
    ESP_LOGW(TAG, "Unconfirmed EP%u cluster %04x attr %04x (submit=%d)", ep, cluster, attr, err);
    return false;
}

void zcl_sample_all(void)
{
    for (uint8_t i=0; i<sensor_registry_get_count(); ++i) {
        if (sensor_registry_read_one(i, &samples[i]) != ESP_OK) {
            samples[i] = (sensor_data_t){0};
            ESP_LOGW(TAG, "No sample on EP%u", sensor_registry_endpoint(i));
        }
    }
}

bool zcl_report_samples(void)
{
    bool ok = true;
    for (uint8_t i=0; i<sensor_registry_get_count(); ++i) {
        const sensor_info_t *info;
        ESP_ERROR_CHECK(sensor_registry_get_sensor(i, &info, NULL));
        for (size_t j=0; j<sizeof(channels)/sizeof(*channels); ++j) {
            const channel_t *ch = &channels[j];
            if (!(info->capabilities & ch->cap)) continue;
            const sensor_value_t *v = (const void *)((const char *)&samples[i] + ch->offset);
            reading_t value;
            if (!v->valid || !encode_measurement(ch->cluster, ch->attr, v->value.f32, &value) ||
                !zcl_report(sensor_registry_endpoint(i), ch->cluster, ch->attr, value)) ok = false;
        }
    }
    return ok;
}
