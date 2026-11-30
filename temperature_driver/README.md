# temperature_driver

ROS driver for DHT22 temperature/humidity sensor connected via a NodeMCU (ESP8266) board over USB serial.

## Hardware Setup

- **Sensor**: DHT22 (AM2302) — temperature + humidity
- **Board**: NodeMCU / ESP8266
- **Connection**: USB serial (default baud rate: 74880)

### Firmware (PlatformIO)

The `dht22_PIO/` folder contains the PlatformIO project for the NodeMCU firmware.

**Requirements**:
- PlatformIO toolchain
- Adafruit "DHT Sensor Library"
- ESP8266 board support (add `http://arduino.esp8266.com/stable/package_esp8266com_index.json` in Arduino IDE → File → Preferences → Extra Board Manager URLs, then install ESP8266)

## ROS Node

`scripts/dht22_node.py` — Reads the board over USB serial and publishes the readings on `/dht22/data`. The port is `~port` (the launch file takes `DHT22_PORT`, ideally a `/dev/serial/by-id/...` link). When it is empty the node takes the first serial adapter with the USB id of an ESP8266 bridge chip (CH340 `1a86:7523`, CP2102 `10c4:ea60`, CH9102 `1a86:55d4`). The FTDI FT232 (`0403:6001`) is deliberately not in the list: the UM7 IMU of the Husky uses it, and opening another device's port would change its baud rate. Without a port the node logs an ERROR (every 60 s) and keeps looking; after a serial error it closes the port and reconnects.

### Launch

```bash
roslaunch temperature_driver dht22.launch
```

**Parameters** (in `launch/dht22.launch`):
| Parameter | Default | Description |
|-----------|---------|-------------|
| `port` | `$DHT22_PORT`, empty = auto-detected | USB serial port |
| `baudrate` | `74880` | Serial baud rate |
| `frame_id` | `dht22_link` | TF frame ID |

### Message

`msg/TemperatureHumidity.msg` — Custom message with temperature (°C) and relative humidity (%).