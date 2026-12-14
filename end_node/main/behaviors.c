#include "behaviors.h"
#include "gnss.h"
#include "zcl_cluster_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if CONFIG_NODE_CAPTURE
static volatile uint32_t pulses;
static void edge(void *ctx) { ++pulses; } // Single writer, aligned 32-bit snapshot.
#endif

#if CONFIG_NODE_GNSS
static float lat, lon;
static bool fix;
#endif

#if CONFIG_SENSOR_SHT30 && CONFIG_SENSOR_SHT4X
#error "SHT30 and SHT4x both use I2C address 0x44 on the shared bus"
#endif

void board_init(void)
{
    const int pins[] = {
#if CONFIG_NODE_POWER_PIN >= 0
        CONFIG_NODE_POWER_PIN,
#endif
#if CONFIG_NODE_OUTPUT
        CONFIG_NODE_OUTPUT_PIN,
#endif
#if CONFIG_NODE_CAPTURE
        CONFIG_NODE_CAPTURE_PIN,
#endif
#if CONFIG_NODE_GNSS
        CONFIG_NODE_GNSS_RX,
#endif
#ifdef CONFIG_SENSOR_I2C_SDA_PIN
        CONFIG_SENSOR_I2C_SDA_PIN, CONFIG_SENSOR_I2C_SCL_PIN,
#endif
#if CONFIG_SENSOR_DHT22
        CONFIG_SENSOR_DHT_PIN,
#endif
#if CONFIG_SENSOR_DS18B20
        CONFIG_SENSOR_DS18B20_PIN,
#endif
#if CONFIG_SENSOR_JSN_SR04T
        CONFIG_SENSOR_JSN_TRIG_PIN, CONFIG_SENSOR_JSN_ECHO_PIN,
#endif
#if CONFIG_SENSOR_HX711
        CONFIG_SENSOR_HX711_SCK_PIN, CONFIG_SENSOR_HX711_DOUT_PIN,
#endif
#if CONFIG_SENSOR_ZE03_NH3
        CONFIG_SENSOR_ZE03_TX_PIN, CONFIG_SENSOR_ZE03_RX_PIN,
#endif
#if CONFIG_SENSOR_SOIL_MOISTURE
        CONFIG_SENSOR_SOIL_ADC_CHANNEL + 1,
#endif
        -1
    };
    uint32_t claimed = 0;
    for (unsigned i=0; i+1<sizeof(pins)/sizeof(*pins); ++i) {
        int pin = pins[i];
        if (!GPIO_IS_VALID_GPIO(pin) || (pin >= 15 && pin <= 21) || (claimed & (1UL << pin))) {
            ESP_LOGE("board", "Invalid, reserved or duplicate GPIO%d", pin);
            ESP_ERROR_CHECK(ESP_ERR_INVALID_ARG);
        }
        claimed |= 1UL << pin;
    }
#if CONFIG_NODE_OUTPUT
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_NODE_OUTPUT_PIN, 0));
    ESP_ERROR_CHECK(gpio_set_direction(CONFIG_NODE_OUTPUT_PIN, GPIO_MODE_INPUT_OUTPUT));
#endif
#if CONFIG_NODE_CAPTURE
    gpio_config_t input = {.mode=GPIO_MODE_INPUT, .pin_bit_mask=1ULL<<CONFIG_NODE_CAPTURE_PIN,
        .pull_down_en=GPIO_PULLDOWN_ENABLE, .intr_type=GPIO_INTR_POSEDGE};
    ESP_ERROR_CHECK(gpio_config(&input));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(CONFIG_NODE_CAPTURE_PIN, edge, NULL));
#endif
#if CONFIG_NODE_POWER_PIN >= 0
    ESP_ERROR_CHECK(gpio_set_direction(CONFIG_NODE_POWER_PIN, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_NODE_POWER_PIN, 1));
#endif
#if CONFIG_NODE_GNSS
    uart_config_t cfg = {.baud_rate=9600, .data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE, .stop_bits=UART_STOP_BITS_1, .source_clk=UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, -1, CONFIG_NODE_GNSS_RX, -1, -1));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, 1024, 0, 0, NULL, 0));
#endif
#if CONFIG_SENSOR_SCD41
    vTaskDelay(pdMS_TO_TICKS(1000));
#else
    vTaskDelay(pdMS_TO_TICKS(50));
#endif
}

void board_power_off(void)
{
#if CONFIG_NODE_POWER_PIN >= 0
    ESP_ERROR_CHECK(gpio_set_level(CONFIG_NODE_POWER_PIN, 0));
#endif
}

bool set_output(bool on)
{
#if CONFIG_NODE_OUTPUT
    return gpio_set_level(CONFIG_NODE_OUTPUT_PIN, on) == ESP_OK;
#else
    return false;
#endif
}

bool report_output(void)
{
#if CONFIG_NODE_OUTPUT
    reading_t state = {.boolean=gpio_get_level(CONFIG_NODE_OUTPUT_PIN)};
    return zcl_report(EP_OUTPUT, CL_SWITCH, 0, state);
#else
    return true;
#endif
}

void sample_position(void)
{
#if CONFIG_NODE_GNSS
    char line[100], c;
    size_t n = 0;
    int64_t deadline = esp_timer_get_time() + CONFIG_NODE_GNSS_TIMEOUT * 1000000LL;
    fix = false;
    uart_flush_input(UART_NUM_1);
    while (esp_timer_get_time() < deadline) {
        if (uart_read_bytes(UART_NUM_1, &c, 1, pdMS_TO_TICKS(50)) != 1) continue;
        if (c == '$') n = 0;
        if (c == '\r' || c == '\n') {
            line[n] = 0;
            if (parse_rmc(line, &lat, &lon)) { fix = true; break; }
            n = 0;
        } else if (n < sizeof(line)-1) line[n++] = c;
    }
#endif
}

bool report_behaviors(void)
{
    bool ok = report_output();
#if CONFIG_NODE_CAPTURE
    ok &= zcl_report(EP_COUNTER, CL_PROJECT, ATTR_COUNT, (reading_t){.count=pulses});
#endif
#if CONFIG_NODE_GNSS
    if (fix) {
        ok &= zcl_report(EP_POSITION, CL_PROJECT, ATTR_LATITUDE, (reading_t){.real=lat});
        ok &= zcl_report(EP_POSITION, CL_PROJECT, ATTR_LONGITUDE, (reading_t){.real=lon});
    }
    ok &= zcl_report(EP_POSITION, CL_PROJECT, ATTR_FIX, (reading_t){.boolean=fix && ok});
#endif
    return ok;
}
