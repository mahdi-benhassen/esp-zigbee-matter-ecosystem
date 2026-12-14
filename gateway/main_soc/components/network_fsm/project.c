#include "project.h"
#include "registry.h"
#include "threshold.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

ESP_EVENT_DEFINE_BASE(ECOSYSTEM_EVENTS);
#define TAG "project"

typedef struct {
    gateway_event_t sample;
    uint16_t interval;
} cached_t;

static SemaphoreHandle_t mutex;
static cached_t cache[CONFIG_ZB_MAX_CHILDREN * 4];
static temperature_rule_t rule;

static cached_t *find(uint64_t eui, uint8_t ep, uint16_t cluster, uint16_t attr)
{
    for (unsigned i=0; i<sizeof(cache)/sizeof(*cache); ++i) {
        gateway_event_t *s = &cache[i].sample;
        if (s->eui == eui && s->endpoint == ep && s->cluster == cluster && s->attribute == attr)
            return &cache[i];
    }
    return NULL;
}

esp_err_t project_latest(uint64_t eui, uint8_t ep, uint16_t cluster, uint16_t attr, gateway_event_t *out)
{
    if (!mutex || !out || !eui) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(mutex, portMAX_DELAY);
    cached_t *item = find(eui, ep, cluster, attr);
    esp_err_t err = ESP_ERR_NOT_FOUND;
    if (item) {
        err = is_fresh(esp_timer_get_time(), item->sample.timestamp_us, item->interval)
              ? ESP_OK : ESP_ERR_TIMEOUT;
        if (!err) *out = item->sample;
    }
    xSemaphoreGive(mutex);
    return err;
}

void project_start(void)
{
    mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(mutex ? ESP_OK : ESP_ERR_NO_MEM);
    nvs_handle_t store;
    if (nvs_open("rule_v1", NVS_READONLY, &store) != ESP_OK) return;
    temperature_rule_t r = {0};
    if (nvs_get_u64(store, "source", &r.source) == ESP_OK &&
        nvs_get_u64(store, "output", &r.output) == ESP_OK &&
        nvs_get_u8(store, "endpoint", &r.endpoint) == ESP_OK &&
        nvs_get_i16(store, "low", &r.low) == ESP_OK && nvs_get_i16(store, "high", &r.high) == ESP_OK &&
        rule_valid(&r)) {
        rule = r;
        ESP_LOGI(TAG, "Temperature indicator enabled");
    } else ESP_LOGW(TAG, "Invalid indicator configuration, disabled");
    nvs_close(store);
}

void project_accept(const gateway_event_t *event, uint16_t interval)
{
    xSemaphoreTake(mutex, portMAX_DELAY);
    cached_t *item = find(event->eui, event->endpoint, event->cluster, event->attribute);
    if (!item) {
        item = cache;
        for (unsigned i=1; i<sizeof(cache)/sizeof(*cache); ++i)
            if (cache[i].sample.timestamp_us < item->sample.timestamp_us) item = &cache[i];
    }
    *item = (cached_t){.sample=*event, .interval=interval};
    if (event->endpoint == EP_STATUS && event->cluster == CL_PROJECT && event->attribute == ATTR_INTERVAL_SEC)
        for (unsigned i=0; i<sizeof(cache)/sizeof(*cache); ++i)
            if (cache[i].sample.eui == event->eui) cache[i].interval = interval;
    xSemaphoreGive(mutex);
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_event_post(ECOSYSTEM_EVENTS, DATA_REPORT, event, sizeof(*event), 0));

    if (event->cluster != CL_TEMP || event->eui != rule.source || event->endpoint != rule.endpoint) return;
    gateway_event_t previous;
    bool on;
    if (project_latest(rule.output, EP_OUTPUT, CL_SWITCH, 0, &previous) == ESP_OK &&
        indicator_change(&rule, event->value.i16, previous.value.boolean, &on)) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(gateway_enqueue_command(rule.output, EP_OUTPUT, on));
    }
}

void project_forget(uint64_t eui)
{
    xSemaphoreTake(mutex, portMAX_DELAY);
    for (unsigned i=0; i<sizeof(cache)/sizeof(*cache); ++i)
        if (cache[i].sample.eui == eui) cache[i] = (cached_t){0};
    xSemaphoreGive(mutex);
}
