# Gateway operation

## Startup and admission

The S3 initializes NVS, the independent `zb_storage` partition, the Matter root and aggregator, and finally the Zigbee task. ESP-Matter initializes Wi-Fi and BLE. Configure network credentials through Matter commissioning. Use the ESP-Matter test setup parameters only in development.

The [coordinator](../gateway/main_soc/components/network_fsm/network_fsm.c) resets the H2 if configured. Only the Zigbee SDK owns the Spinel UART. It runs BDB initialization, forms a new network on the configured channel for a factory-new coordinator or restores the previous one. The application closes admission after startup. Holding the local pairing button for 1.5 seconds opens joining for 60 seconds. The default is active-low GPIO0. Release it before power-up. Failure to start within 90 seconds triggers a delayed restart without erasing NVS.

An optional strict profile enables `CONFIG_ECOSYSTEM_INSTALL_CODES=y` on both products. Provision the following blobs in the main NVS partition under namespace `provision` before enabling this mode. Use your manufacturing process to protect and validate these device-specific credentials. The firmware never prints the codes.

| Device | NVS key | Binary format |
| --- | --- | --- |
| Node | `install_code` | 16 unique install-code bytes plus the standard 2-byte CRC |
| Gateway | `joiners` | Concatenated 26-byte records. Each is an 8-byte EUI-64 in little-endian order followed by the matching 18-byte install code. Up to `CONFIG_ZB_MAX_CHILDREN` records. |

Missing records or SDK rejection prevent strict commissioning. The default lab profile uses a bounded join window without requiring install codes. Generate individual production data and configure secure storage before field use. See [Espressif Zigbee security](https://docs.espressif.com/projects/esp-zigbee-sdk/en/latest/esp32h2/api-reference/esp_zigbee_core/security.html).

## Reports, commands and persistence

The Zigbee callback validates incoming types and copies report values into a bounded queue. The gateway task owns the membership table. Device identity is EUI-64. Rejoining with a new address updates the same member. The coordinator resolves the current address before sending commands. The registry persists membership and reporting interval changes under `gateway/members_v1`. Freshness timestamps are local to each boot.

The [Matter adapter](../gateway/main_soc/main/matter_bridge.cpp) creates a dynamic child for every supported combination of EUI-64, source endpoint and cluster. New endpoints appear on the first valid report. Applications using other Zigbee equipment must configure it to send compatible reports to endpoint 100. The firmware does not automatically interview or bind arbitrary third-party devices.

| Zigbee server | Matter representation | Units |
| --- | --- | --- |
| Temperature measurement | Temperature sensor | Signed hundredths of °C |
| Relative humidity | Humidity sensor | Hundredths of percent |
| On/Off | On/off light for an indicator | Boolean |

The default build allows 16 Matter endpoints including the root and aggregator. The resulting 14 bridged channels are a separate limit from the Zigbee child count. Two temperatures and one humidity consume three channels. The map is stored in `zb_matter/mapping_v1` alongside ESP-Matter's own persistent records. Changing capacity or partition layout requires a migration plan.

The adapter marks a restored channel unreachable until its first report. Two missed reporting periods plus 90 seconds make a channel stale. A Matter on/off request queues a Zigbee command. A matching GPIO report confirms state. When no matching report arrives in five seconds the adapter restores the previous confirmed value and marks the channel unreachable. The Matter write can be visible provisionally during this interval. GPIO feedback cannot confirm that a connected load operated.

## Integration boundaries

Subscribe to `ECOSYSTEM_EVENTS` with ID `DATA_REPORT` on the ESP-IDF default event loop. The [project interface](../gateway/main_soc/components/network_fsm/include/project.h) passes a copy of each validated report. The bounded RAM cache retains four channels per configured child on average and evicts the oldest entry when full. Call `project_latest` with EUI-64, endpoint, cluster and attribute to retrieve a fresh sample. It returns an error for stale or absent readings.

An optional local temperature indicator is disabled by default. Provision namespace `rule_v1` with `source` and `output` (u64 EUI-64s), `endpoint` (u8 source endpoint), `low` and `high` (i16 hundredths of °C). At or above high, a source temperature report requests on at output EP20. At or below low, it requests off. Between thresholds it does nothing. Missing or stale output feedback suppresses commands. Use only for an indicator on an isolated test setup.
 Keep blocking work outside the Zigbee callback and the Matter lock. The SDK owns Matter commissioning, the network task owns Zigbee and only the application task modifies the registry. Add project-specific translation for proprietary data only where the target model matches its meaning.

The example targets a single coordinator and one aggregator. It does not implement MQTT, cloud connectivity, remote OTA delivery, a web server or safety-rated control. See the [Espressif bridge example](https://github.com/espressif/esp-matter/blob/main/examples/bridge_apps/zigbee_bridge/README.md) for the reference architecture.
