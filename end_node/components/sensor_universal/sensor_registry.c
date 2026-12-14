/**
 * @file sensor_registry.c
 * @brief Universal Sensor Registry Implementation
 *
 * Collects all enabled sensor drivers (selected via menuconfig/Kconfig)
 * and provides a unified interface. ZCL cluster auto-registration uses
 * the combined capability mask.
 *
 * @author IoT Ecosystem Build
 * @version 1.1.0-universal
 */

#include "sensor_registry.h"
#include "ecosystem.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>
#include <math.h>

#define TAG "SENSOR_REG"

/*=============================================================================
 * MODULE STATE
 *============================================================================*/

/** Max number of sensor slots */
#define MAX_SENSORS 16

static struct {
    const sensor_ops_t *ops;
    const sensor_info_t *info;
    uint8_t endpoint;
    bool initialized;
} s_sensors[MAX_SENSORS] = {0};

static uint8_t s_sensor_count = 0;
static uint32_t s_combined_caps = 0;
static bool s_registry_initialized = false;
static SemaphoreHandle_t s_registry_mutex = NULL;

static i2c_master_bus_handle_t s_shared_i2c_bus = NULL;
static SemaphoreHandle_t s_i2c_mutex = NULL;

/*=============================================================================
 * STATIC: Register a sensor at init time
 *============================================================================*/

static esp_err_t register_sensor(uint8_t endpoint, const sensor_ops_t *ops)
{
    if (ops == NULL || s_sensor_count >= MAX_SENSORS) {
        return ESP_ERR_NO_MEM;
    }

    const sensor_info_t *info = ops->get_info();
    if (info == NULL) {
        ESP_LOGW(TAG, "Sensor has no info, skipping");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Registering sensor: %s (%s) caps=0x%08X",
             info->name, info->model, info->capabilities);

    /* Initialize the sensor */
    esp_err_t err = ops->init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Sensor %s init failed: %s", info->name, esp_err_to_name(err));
    }

    s_sensors[s_sensor_count].endpoint = endpoint;
    s_sensors[s_sensor_count].ops = ops;
    s_sensors[s_sensor_count].info = info;
    s_sensors[s_sensor_count].initialized = err == ESP_OK;
    s_combined_caps |= info->capabilities;
    s_sensor_count++;

    ESP_LOGI(TAG, "  -> Registered (total: %d)", s_sensor_count);
    return ESP_OK;
}

/*=============================================================================
 * PUBLIC API
 *============================================================================*/

esp_err_t sensor_registry_init(void)
{
    if (s_registry_mutex == NULL) {
        s_registry_mutex = xSemaphoreCreateMutex();
        if (s_registry_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    if (s_i2c_mutex == NULL) {
        s_i2c_mutex = xSemaphoreCreateMutex();
        if (s_i2c_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    xSemaphoreTake(s_registry_mutex, portMAX_DELAY);

    if (s_registry_initialized) {
        xSemaphoreGive(s_registry_mutex);
        return ESP_OK;
    }

    ESP_LOGI(TAG, "=== Initializing Sensor Registry ===");
    s_sensor_count = 0;
    s_combined_caps = 0;
    memset(s_sensors, 0, sizeof(s_sensors));

    /*
     * Register each enabled sensor (controlled by Kconfig).
     * The order determines read priority if multiple sensors
     * provide the same capability.
     */

#ifdef CONFIG_SENSOR_SHT30
    register_sensor(EP_SHT30, &sht30_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_SHT4X
    register_sensor(EP_SHT4X, &sht4x_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_AHT20
    register_sensor(EP_AHT20, &aht20_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_DHT22
    register_sensor(EP_DHT22, &dht22_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_INTERNAL
    register_sensor(EP_INTERNAL, &internal_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_BME280
    register_sensor(EP_BME280, &bme280_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_BH1750
    register_sensor(EP_BH1750, &bh1750_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_VEML7700
    register_sensor(EP_VEML7700, &veml7700_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_SCD41
    register_sensor(EP_SCD41, &scd41_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_DS18B20
    register_sensor(EP_ROOT, &ds18b20_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_ZE03_NH3
    register_sensor(EP_NH3, &ze03_nh3_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_SOIL_MOISTURE
    register_sensor(EP_SOIL, &soil_moisture_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_JSN_SR04T
    register_sensor(EP_RANGE, &jsn_sr04t_sensor_ops);
#endif

#ifdef CONFIG_SENSOR_HX711
    register_sensor(EP_WEIGHT, &hx711_sensor_ops);
#endif

    /* Fallback: if nothing registered, use stub */
#ifdef CONFIG_SENSOR_STUB
    if (s_sensor_count == 0) {
        ESP_LOGW(TAG, "No sensors registered, using stub");
        register_sensor(EP_SIMULATION, &stub_sensor_ops);
    }
#endif

    s_registry_initialized = true;

    ESP_LOGI(TAG, "=== Registry Summary ===");
    ESP_LOGI(TAG, "  Active sensors: %d", s_sensor_count);
    ESP_LOGI(TAG, "  Capabilities: 0x%08X", s_combined_caps);
    sensor_registry_print();

    xSemaphoreGive(s_registry_mutex);
    return (s_sensor_count > 0) ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t sensor_registry_deinit(void)
{
    if (s_registry_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_registry_mutex, portMAX_DELAY);

    for (int i = 0; i < s_sensor_count; i++) {
        if (s_sensors[i].initialized && s_sensors[i].ops->deinit) {
            s_sensors[i].ops->deinit();
        }
    }
    s_sensor_count = 0;
    s_combined_caps = 0;
    s_registry_initialized = false;
    memset(s_sensors, 0, sizeof(s_sensors));

    if (s_i2c_mutex != NULL) {
        xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
    }
    if (s_shared_i2c_bus != NULL) {
        i2c_del_master_bus(s_shared_i2c_bus);
        s_shared_i2c_bus = NULL;
    }
    if (s_i2c_mutex != NULL) {
        xSemaphoreGive(s_i2c_mutex);
    }

    xSemaphoreGive(s_registry_mutex);
    return ESP_OK;
}

uint8_t sensor_registry_endpoint(uint8_t index)
{
    return index < s_sensor_count ? s_sensors[index].endpoint : 0;
}

esp_err_t sensor_registry_read_one(uint8_t index, sensor_data_t *data)
{
    if (!data || !s_registry_mutex) return ESP_ERR_INVALID_ARG;
    memset(data, 0, sizeof(*data));
    xSemaphoreTake(s_registry_mutex, portMAX_DELAY);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (index < s_sensor_count && s_sensors[index].initialized) {
        err = s_sensors[index].ops->read(data);
    }
    xSemaphoreGive(s_registry_mutex);
    return err;
}

esp_err_t sensor_registry_sleep_all(void)
{
    if (s_registry_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_registry_mutex, portMAX_DELAY);
    for (int i = 0; i < s_sensor_count; i++) {
        if (s_sensors[i].initialized && s_sensors[i].ops->sleep) {
            s_sensors[i].ops->sleep();
        }
    }
    xSemaphoreGive(s_registry_mutex);
    return ESP_OK;
}

esp_err_t sensor_registry_wakeup_all(void)
{
    if (s_registry_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_registry_mutex, portMAX_DELAY);
    for (int i = 0; i < s_sensor_count; i++) {
        if (s_sensors[i].initialized && s_sensors[i].ops->wakeup) {
            s_sensors[i].ops->wakeup();
        }
    }
    xSemaphoreGive(s_registry_mutex);
    return ESP_OK;
}

uint32_t sensor_registry_get_capabilities(void)
{
    return s_combined_caps;
}

uint8_t sensor_registry_get_count(void)
{
    return s_sensor_count;
}

esp_err_t sensor_registry_get_sensor(uint8_t idx, const sensor_info_t **info,
                                      const sensor_ops_t **ops)
{
    if (idx >= s_sensor_count || info == NULL) {
        return ESP_ERR_NOT_FOUND;
    }
    *info = s_sensors[idx].info;
    if (ops) *ops = s_sensors[idx].ops;
    return ESP_OK;
}

void sensor_registry_print(void)
{
    ESP_LOGI(TAG, "Registered sensors:");
    for (int i = 0; i < s_sensor_count; i++) {
        const sensor_info_t *info = s_sensors[i].info;
        ESP_LOGI(TAG, "  [%d] %s (%s) caps=0x%04X interval=%lums sleep=%s",
                 i, info->name, info->model, info->capabilities,
                 info->default_interval_ms,
                 info->supports_sleep ? "yes" : "no");
    }
}

#ifndef CONFIG_SENSOR_I2C_SDA_PIN
#define CONFIG_SENSOR_I2C_SDA_PIN 6
#endif
#ifndef CONFIG_SENSOR_I2C_SCL_PIN
#define CONFIG_SENSOR_I2C_SCL_PIN 7
#endif



i2c_master_bus_handle_t sensor_registry_get_i2c_bus(void)
{
    if (s_i2c_mutex == NULL) {
        s_i2c_mutex = xSemaphoreCreateMutex();
        if (s_i2c_mutex == NULL) return NULL;
    }

    xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);

    if (s_shared_i2c_bus == NULL) {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = 0,
            .sda_io_num = CONFIG_SENSOR_I2C_SDA_PIN,
            .scl_io_num = CONFIG_SENSOR_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        esp_err_t err = i2c_new_master_bus(&bus_config, &s_shared_i2c_bus);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to create shared I2C bus: %s", esp_err_to_name(err));
            s_shared_i2c_bus = NULL;
        } else {
            ESP_LOGI(TAG, "Shared I2C bus initialized: SDA=GPIO%d, SCL=GPIO%d", 
                     CONFIG_SENSOR_I2C_SDA_PIN, CONFIG_SENSOR_I2C_SCL_PIN);
        }
    }

    xSemaphoreGive(s_i2c_mutex);
    return s_shared_i2c_bus;
}
