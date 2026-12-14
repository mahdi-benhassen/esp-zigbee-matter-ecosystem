# Firmware dependencies

| Dependency | Version | Role |
| --- | --- | --- |
| ESP-IDF | 5.5.4 | Build system, FreeRTOS, drivers, NVS and OpenThread radio |
| espressif/esp-zigbee-lib | 2.0.1 | Native 2.x Zigbee coordinator and end device APIs |
| espressif/esp_matter | 1.4.2~2 | Wi-Fi Matter bridge, dynamic endpoints, commissioning and persistent device records |

The [node](../end_node/main/idf_component.yml) and [gateway](../gateway/main_soc/main/idf_component.yml) manifests select the SDK components. The radio uses ESP-IDF's OpenThread RCP runtime for the Spinel transport. The application network is Zigbee. Each firmware directory is a separate ESP-IDF project.

Reference implementations include Espressif's [Zigbee gateway](https://github.com/espressif/esp-zigbee-sdk/tree/main/examples/zigbee_gateway), [Matter bridge](https://github.com/espressif/esp-matter/tree/main/examples/bridge_apps/zigbee_bridge) and [ESP-IDF 5.5.4 radio](https://github.com/espressif/esp-idf/tree/v5.5.4/examples/openthread/ot_rcp). Use the component headers shipped with the pinned versions when upstream examples change.
