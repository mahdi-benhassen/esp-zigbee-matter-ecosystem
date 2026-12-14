# ESP32 Zigbee nodes and Matter gateway

The ESP32-S3 runs a Zigbee coordinator and a Wi-Fi Matter bridge. An ESP32-H2 provides its IEEE 802.15.4 radio over UART. Each additional H2 runs one configurable Zigbee node. No Thread border router is required.

This is development firmware. Test the radio link, pairing, data delivery, power draw and output behavior on your board before deployment. The bridge uses ESP-Matter development credentials by default. Use isolated test networks and a test indicator for initial commissioning.

## Choose a node

| Profile | Default behavior | Hardware |
| --- | --- | --- |
| No overlay | Simulated temperature and humidity, 30-second sleep | H2 only |
| [environment](end_node/profiles/environment.defaults) | Air and root temperatures, humidity, 15-minute sleep | SHT4x and DS18B20 |
| [agriculture](end_node/profiles/agriculture.defaults) | Air, humidity, pressure, root temperature and soil moisture, 15-minute sleep | BME280, DS18B20 and analog soil probe |
| [output](end_node/profiles/output.defaults) | Always awake, on/off control with GPIO readback | Active-high indicator on GPIO5 |
| [capture](end_node/profiles/capture.defaults) | Rising-edge count since boot, reported every minute | Digital input on GPIO5 |
| [gnss](end_node/profiles/gnss.defaults) | Read NMEA RMC for up to 20 seconds, report position or no fix, sleep five minutes | UART1 RX on GPIO3 at 9600 baud |
| [monitor](end_node/profiles/monitor.defaults) | Continuous sensing, on/off and pulse count | SHT4x, output GPIO5, input GPIO3 |

Temperature, humidity and on/off are mapped to Matter. All measurements also go to the local gateway event stream and freshness cache. An optional two-threshold temperature rule can drive a test indicator. The [wire contract](shared/ecosystem.h) maps persistent endpoints, attributes and units. Keep identifiers stable across firmware releases.

## Build in ESP-IDF 5.5.4

Activate your ESP-IDF environment in the repository root. Give each variant a separate build directory and sdkconfig. The examples work in PowerShell and Bash.

```sh
cd gateway/rcp_soc
idf.py -B build/radio -D SDKCONFIG=build/radio/sdkconfig -D IDF_TARGET=esp32h2 build
cd ../main_soc
idf.py -B build/bridge -D SDKCONFIG=build/bridge/sdkconfig -D IDF_TARGET=esp32s3 build
cd ../../end_node
idf.py -B build/environment -D SDKCONFIG=build/environment/sdkconfig -D IDF_TARGET=esp32h2 -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;profiles/environment.defaults" build
idf.py -B build/output -D SDKCONFIG=build/output/sdkconfig -D IDF_TARGET=esp32h2 -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;profiles/output.defaults" build
```

For the simulation omit the overlay and use a fresh build directory. For another variant replace all three occurrences of the profile name. Use the same options with `menuconfig` to adjust hardware and timings. Existing sdkconfig values override defaults. Keep old development configurations separate.

**Migration warning.** The S3 partition layout changed to provide Zigbee NVS and two large app slots. Back up provisioning data and use a spare gateway for first tests. An old layout requires a planned migration or fresh provisioning. Do not apply the new table as an in-place OTA upgrade. OTA slots alone do not implement an updater.

## First integration test

1. Check [board wiring](docs/hardware_configuration_guide.md). Build and flash the radio, then the host, then the selected nodes. In each project use the same build options, replacing `build` at the end of the command with `-p PORT flash monitor`. Use the actual serial port of that board. The radio intentionally has no console on its Spinel UART.
2. Wait for the host's Zigbee ready log. Release the pairing button after boot, then hold it for 1.5 seconds to permit joining for 60 seconds. Start a new node within the window.
3. Check the host log for the EUI-64, endpoint, cluster, attribute and value. A new device announcement alone does not count as a sample.
4. Commission the S3 with a Matter controller using the setup information from the ESP-Matter build. Subscribe to temperature and humidity. Toggle the output and compare it with the physical indicator and the next report.
5. Restart the gateway, verify the same Matter endpoints return and wait for a fresh report. For the sleeping node confirm a second report without reopening joining.

See the [gateway guide](docs/gateway_guide.md), [node guide](docs/end_node_guide.md), [build and tests](docs/cicd_guide.md), [dependencies](docs/libraries_and_sdks.md) and [original review](docs/architecture_review.md).
