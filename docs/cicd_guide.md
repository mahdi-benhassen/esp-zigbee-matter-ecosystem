# Builds and tests

The [workflow](../.github/workflows/build-and-release.yml) runs on pull requests, main or master pushes and version tags. It uses ESP-IDF 5.5.4. Independent jobs cover the S3 bridge, H2 radio, simulation and six hardware profiles. Each profile builds from a clean sdkconfig. CI checks the selected options, rejects unintentional simulation and packages the binaries with their own flash arguments and dependency record. Version tags create releases only after all jobs pass. Local changes alone do not trigger the workflow.

To package a local build, run `python tools/package_firmware.py gateway/main_soc/build/bridge build/firmware/gateway.zip` from the root. Use the actual build directory for each target. The packager checks flash file sizes and offsets and writes SHA-256 hashes. Keep the archive private if you embed local credentials.

## Portable tests

From the project root, with a host C compiler and CMake installed, run

```sh
cmake -S tests -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

These tests exercise registry holes, address reuse, repeated joins, freshness after deep sleep, conversion bounds, GNSS hemispheres, no-fix status and checksum rejection. They do not emulate the Zigbee network or Matter controller.

## Hardware acceptance

1. Start the gateway with no nodes and verify the admission window stays closed. Check the disconnected-radio error path, then restore the radio.
2. Open the pairing window, join the simulation node and verify two reports across deep sleep with increasing reception times. Confirm the second report requires no further button press.
3. Join the environment node and verify air and probe temperatures have separate endpoint IDs. Disconnect a probe and verify only its channel becomes stale. Confirm no simulated reading replaces the missing measurement.
4. Join a powered output node. Verify local default-off behavior. Commission Matter, read the aggregator's PartsList and subscribe to sensor changes. Test both on and off using an indicator. Disconnect the output node and verify a command timeout rolls back its provisional state.
5. Power-cycle the gateway and compare Matter endpoint IDs. Rejoining with a new Zigbee short address must update the existing device. Remove a middle member of a three-device table and check the final member still receives freshness updates.
6. Verify the counter with a known pulse train. Replay valid and invalid NMEA data. Check the measured current of the whole wake and sleep cycle, including association failure. Record actual results for the chosen board and firmware versions.

Use the [build instructions](../README.md) and the [board guide](hardware_configuration_guide.md) before flashing.
