# Board configuration

## S3 host and H2 radio

Use an ESP32-S3 with 8 MiB flash and an ESP32-H2 with 4 MiB. The example uses separate development boards with a common ground. Check the actual schematic for console connections and reserved pins.

| ESP32-S3 host | ESP32-H2 radio |
| --- | --- |
| GPIO17 UART1 TX | GPIO23 UART0 RX |
| GPIO18 UART1 RX | GPIO24 UART0 TX |
| GPIO9 reset output | EN, optional. Set RCP_RESET_GPIO to -1 if omitted |
| GND | GND |

Both sides use 115200 baud, 8N1. The radio firmware reserves the UART for Spinel, with the console disabled. Avoid connecting a USB-to-UART bridge that drives the same pins. Select the appropriate USB/JTAG or programming interface on your board. GPIO0 on the S3 is the default local pairing button. This is a strapping pin, so release it during boot.

## H2 application nodes

Pins below are defaults for the independent end node. Choose compatible combinations in the [node menu](../end_node/main/Kconfig.projbuild). Pin numbers differ across boards. Check the board's flash, strapping, USB and console pins before connecting equipment.

| Function | Default | Notes |
| --- | --- | --- |
| I²C | GPIO6 SDA and GPIO7 SCL | Shared bus. Check for identical sensor addresses. |
| DS18B20 or DHT22 | GPIO5 | Assign separate pins to use both. |
| Power enable | Disabled, -1 | Set an active-high load switch control if installed. GPIO4 is one possible assignment. |
| Ammonia | UART1 TX24 RX23 | Conflicts with the GNSS UART. |
| Soil probe | ADC1 channel 1 | GPIO2 on H2. Use the calibrated input range. |
| Distance | Trigger GPIO0, echo GPIO1 | Check logic levels on both sides. |
| HX711 | Clock GPIO10, data GPIO11 | Configure signed tare and gain before enabling measurements. |
| Output | GPIO5 | Active high. Starts off and reads the GPIO pad after commands. |
| Pulse input | GPIO3 or GPIO5 in capture profile | Rising edge, internal pull-down. |
| GNSS | GPIO3 RX | UART1, 9600 baud 8N1. RMC messages with checksums. |

The node checks duplicate and reserved pin assignments before starting drivers. This check cannot detect externally connected hardware. The default output profile is intended for an indicator. A GPIO is a logic signal. Equipment control needs an appropriate interface, independent interlocks and local failure handling for the installation.
