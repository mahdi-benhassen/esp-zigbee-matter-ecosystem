#include "matter_bridge.h"
#include "registry.h"
#include <esp_matter.h>
#include <esp_matter_bridge.h>
#include <esp_timer.h>
#include <nvs.h>

using namespace esp_matter;
namespace bridge = esp_matter_bridge;
namespace {
constexpr char TAG[] = "bridge";
constexpr size_t capacity = (MAX_BRIDGED_DEVICE_COUNT);
constexpr uint32_t basic_cluster = 0x0039;
constexpr uint32_t reachable_attr = 0x0011;

struct Mapping {
    uint64_t eui;
    uint16_t cluster;
    uint16_t matter_ep;
    uint8_t zigbee_ep;
};

struct Channel {
    Mapping key;
    bridge::device_t *device;
    int64_t last_seen;
    int64_t command_deadline;
    uint16_t interval;
    bool reachable;
    bool confirmed;
    bool requested;
};

Channel channels[capacity];
node_t *root;
uint16_t aggregator;
nvs_handle_t store;

// All channel changes, including Matter callbacks, run under the CHIP stack lock.
// Commands cross to the gateway task by queue, never by taking the Zigbee lock here.
struct Guard {
    lock::status_t status = lock::chip_stack_lock(portMAX_DELAY);
    ~Guard() { if (status == lock::SUCCESS) lock::chip_stack_unlock(); }
};

uint32_t device_type(uint16_t cluster)
{
    switch (cluster) {
    case CL_TEMP: return endpoint::temperature_sensor::get_device_type_id();
    case CL_HUMIDITY: return endpoint::humidity_sensor::get_device_type_id();
    case CL_SWITCH: return endpoint::on_off_light::get_device_type_id();
    default: return 0;
    }
}

esp_err_t add_type(endpoint_t *ep, uint32_t type, void *)
{
    if (type == device_type(CL_TEMP)) {
        endpoint::temperature_sensor::config_t cfg;
        return endpoint::temperature_sensor::add(ep, &cfg);
    }
    if (type == device_type(CL_HUMIDITY)) {
        endpoint::humidity_sensor::config_t cfg;
        return endpoint::humidity_sensor::add(ep, &cfg);
    }
    if (type == device_type(CL_SWITCH)) {
        endpoint::on_off_light::config_t cfg;
        return endpoint::on_off_light::add(ep, &cfg);
    }
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t update(attribute::callback_type_t type, uint16_t ep, uint32_t cl, uint32_t attr,
                 esp_matter_attr_val_t *val, void *ctx)
{
    if (type != attribute::PRE_UPDATE || cl != CL_SWITCH || attr != 0) return ESP_OK;
    auto *ch = static_cast<Channel *>(ctx);
    if (!ch || !val || ep != ch->key.matter_ep || ch->key.cluster != CL_SWITCH ||
        !ch->reachable || ch->command_deadline) return ESP_ERR_INVALID_STATE;
    esp_err_t err = gateway_enqueue_command(ch->key.eui, ch->key.zigbee_ep, val->val.b);
    if (!err) {
        ch->requested = val->val.b;
        ch->command_deadline = esp_timer_get_time() + 5000000;
    }
    return err;
}

void reachability(Channel &ch, bool reachable)
{
    auto val = esp_matter_bool(reachable);
    if (attribute::report(ch.key.matter_ep, basic_cluster, reachable_attr, &val) == ESP_OK)
        ch.reachable = reachable;
}

Channel *lookup(const gateway_event_t &e)
{
    for (auto &ch : channels)
        if (ch.device && ch.key.eui == e.eui && ch.key.cluster == e.cluster &&
            ch.key.zigbee_ep == e.endpoint) return &ch;
    return nullptr;
}

esp_err_t persist()
{
    Mapping keys[capacity] = {};
    for (size_t i=0; i<capacity; ++i) keys[i] = channels[i].key;
    esp_err_t err = nvs_set_blob(store, "mapping_v1", keys, sizeof(keys));
    return err ? err : nvs_commit(store);
}

Channel *attach(const gateway_event_t &e)
{
    for (auto &ch : channels) {
        if (ch.key.eui) continue;
        ch.key = {e.eui, e.cluster, 0, e.endpoint};
        ch.device = bridge::create_device(root, aggregator, device_type(e.cluster), &ch);
        if (ch.device) {
            ch.key.matter_ep = endpoint::get_id(ch.device->endpoint);
            if (endpoint::enable(ch.device->endpoint) == ESP_OK && persist() == ESP_OK) {
                ESP_LOGI(TAG, "Mapped Zigbee EP%u cluster %04x to Matter EP%u",
                         e.endpoint, e.cluster, ch.key.matter_ep);
                return &ch;
            }
            bridge::remove_device(ch.device);
        }
        ch = {};
        return nullptr;
    }
    return nullptr;
}

void rollback(Channel &ch)
{
    ESP_LOGW(TAG, "No matching output confirmation on Matter EP%u", ch.key.matter_ep);
    ch.command_deadline = 0;
    auto val = esp_matter_bool(ch.confirmed);
    ESP_ERROR_CHECK_WITHOUT_ABORT(attribute::report(ch.key.matter_ep, CL_SWITCH, 0, &val));
    reachability(ch, false);
}
} // namespace

esp_err_t bridge_start(void)
{
    esp_err_t err = nvs_open("zb_matter", NVS_READWRITE, &store);
    if (err) return err;
    Mapping keys[capacity] = {};
    size_t size = sizeof(keys);
    err = nvs_get_blob(store, "mapping_v1", keys, &size);
    if (err && err != ESP_ERR_NVS_NOT_FOUND) return err;
    if (!err && size != sizeof(keys)) return ESP_ERR_INVALID_SIZE;
    node::config_t cfg;
    root = node::create(&cfg, update, nullptr);
    if (!root) return ESP_ERR_NO_MEM;
    endpoint::aggregator::config_t agg_cfg;
    endpoint_t *agg = endpoint::aggregator::create(root, &agg_cfg, ENDPOINT_FLAG_NONE, nullptr);
    if (!agg) return ESP_ERR_NO_MEM;
    aggregator = endpoint::get_id(agg);
    err = esp_matter::start(nullptr);
    if (err) return err;
    Guard guard;
    if (guard.status == lock::FAILED) return ESP_FAIL;
    err = bridge::initialize(root, add_type);
    if (err) return err;
    for (size_t i=0; i<capacity; ++i) {
        if (!keys[i].eui) continue;
        Channel &ch = channels[i];
        ch.key = keys[i];
        ch.device = bridge::resume_device(root, ch.key.matter_ep, &ch);
        if (!ch.device || ch.device->persistent_info.device_type_id != device_type(ch.key.cluster) ||
            endpoint::enable(ch.device->endpoint) != ESP_OK) return ESP_ERR_INVALID_STATE;
        reachability(ch, false);
    }
    return ESP_OK;
}

void bridge_report(const gateway_event_t *e, uint16_t interval)
{
    Guard guard;
    if (guard.status == lock::FAILED) return;
    if (e->cluster == CL_PROJECT && e->endpoint == EP_STATUS && e->attribute == ATTR_INTERVAL_SEC) {
        for (auto &ch : channels) if (ch.key.eui == e->eui) ch.interval = interval;
        return;
    }
    if (!device_type(e->cluster) || e->attribute != 0) return;
    Channel *ch = lookup(*e);
    if (!ch) ch = attach(*e);
    if (!ch) {
        ESP_LOGE(TAG, "No available Matter endpoint or creation failed");
        return;
    }
    auto value = e->cluster == CL_TEMP ? esp_matter_nullable_int16(e->value.i16) :
                 e->cluster == CL_HUMIDITY ? esp_matter_nullable_uint16(e->value.u16) :
                 esp_matter_bool(e->value.boolean);
    if (attribute::report(ch->key.matter_ep, e->cluster, 0, &value) != ESP_OK) {
        ESP_LOGE(TAG, "Attribute update failed on EP%u", ch->key.matter_ep);
        return;
    }
    ch->last_seen = e->timestamp_us;
    ch->interval = interval;
    if (!ch->reachable) reachability(*ch, true);
    if (e->cluster == CL_SWITCH) {
        ch->confirmed = e->value.boolean;
        if (ch->command_deadline && ch->requested == ch->confirmed &&
            e->timestamp_us >= ch->command_deadline - 5000000) ch->command_deadline = 0;
    }
}

void bridge_remove(uint64_t eui)
{
    Guard guard;
    if (guard.status == lock::FAILED) return;
    for (auto &ch : channels) {
        if (!ch.device || ch.key.eui != eui) continue;
        // The SDK frees the device even when endpoint destruction returns an error.
        ESP_ERROR_CHECK_WITHOUT_ABORT(bridge::remove_device(ch.device));
        ch = {};
    }
    ESP_ERROR_CHECK_WITHOUT_ABORT(persist());
}

void bridge_tick(int64_t now)
{
    Guard guard;
    if (guard.status == lock::FAILED) return;
    for (auto &ch : channels) {
        if (!ch.device) continue;
        if (ch.command_deadline && ch.command_deadline <= now) rollback(ch);
        if (ch.reachable && !is_fresh(now, ch.last_seen, ch.interval)) reachability(ch, false);
    }
}

void bridge_command_failed(const gateway_event_t *e)
{
    Guard guard;
    if (guard.status == lock::FAILED) return;
    Channel *ch = lookup(*e);
    if (ch && ch->command_deadline) rollback(*ch);
}
