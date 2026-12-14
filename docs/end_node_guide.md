# Node profiles and extension points

Each profile overlays [sdkconfig.defaults](../end_node/sdkconfig.defaults) on ESP-IDF 5.5.4. Keep a separate sdkconfig per profile. For new projects copy a file from [profiles](../end_node/profiles), choose hardware in Kconfig and assign a power mode. Rebuild with that overlay. One compiled image can serve devices with different timing settings.

## Runtime

- Sleepy nodes energize the optional rail, initialize drivers, sample once, join or restore the network and report. The task waits for Zigbee send confirmations with individual timeouts, then shuts down the drivers and sleeps. Failed association retries on the next wake. The wake interval excludes awake time.
- Always-on nodes keep their receiver on. They sample and report at separate intervals. Output changes request immediate GPIO readback. Capture counts rising edges in a volatile 32-bit counter. It resets on reboot, wraps naturally and has no debounce. Use a hardware counter for high-rate events.
- The GNSS behavior reads 9600-baud UART1 RMC sentences, validates the NMEA checksum, fix flag and coordinate bounds, and publishes decimal degrees or a false fix flag. Consumers must discard coordinates while fix is false. It shares UART1 with the ammonia driver, so those selections are mutually exclusive.
- The optional `profile_v1` NVS namespace accepts unsigned 16-bit values `sleep_sec` (5–1800), `read_sec` (5–3600) and `report_sec` (10–3600). The node reads them at boot. Invalid settings fall back to the build profile and sampling cannot be slower than reporting.
- The HX711 driver needs signed tare and counts per kilogram. A zero gain disables readings until calibrated. Soil probe values depend on the driver calibration and soil characteristics. Calibrate on the actual installation.

## Wire format

Reports are directed to coordinator address 0, endpoint 100. Each driver has one fixed source endpoint even if another sensor fails to initialize. Standard clusters use measured value attribute 0. Pressure is hPa, CO₂ is a volume fraction, illuminance uses the logarithmic ZCL representation, and temperature and humidity use hundredths.

| Source endpoint | Driver or behavior |
| --- | --- |
| 1 | Reporting interval |
| 2 | DS18B20 |
| 3, 4, 5 | SHT4x, SHT30, AHT20 |
| 6, 7, 8 | BME280, internal temperature, DHT22 |
| 9, 10, 11 | BH1750, VEML7700, SCD41 |
| 12, 13, 14, 15 | ZE03-NH3, soil probe, distance, weight |
| 16 | Simulation |
| 20, 21, 22 | Output, pulse counter, GNSS |

Project cluster `0xFC10` is private to these devices. Attributes 1–9 are interval seconds (uint16), soil percent, ammonia ppm, distance cm, mass kg, count (uint32), fix (boolean), latitude and longitude. The remaining numeric fields use float32. These attributes are read-only and reportable.

## Adding a task

1. Add hardware support to [sensor_drivers](../end_node/components/sensor_drivers) using `sensor_ops_t` and the shared I²C bus. Register the selected driver with a unique endpoint in [sensor_registry.c](../end_node/components/sensor_universal/sensor_registry.c).
2. Reuse a channel from [the ZCL component](../end_node/components/zcl_clusters/zcl_cluster_config.c) or extend the [shared contract](../shared/ecosystem.h). Register matching server and client clusters, check units, then add conversion and rejection tests.
3. Put interrupt, UART stream and output tasks in [behaviors.c](../end_node/main/behaviors.c). Use time budgets for acquisition. Never block the stack callback on peripheral reads.
4. Add a profile to CI and run a physical test covering loss of the sensor, a gateway restart and recovery.

One instance of each existing driver is supported. Multiple different temperature drivers stay separate. Two identical sensors on separate addresses require a driver with per-instance context and a second endpoint.
