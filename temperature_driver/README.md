# temperature_driver

ROS 2 driver for a DHT22 temperature/humidity sensor read by a NodeMCU (ESP8266) board over USB serial.

## Hardware setup

- **Sensor**: DHT22 (AM2302), temperature and relative humidity, data pin on GPIO 4 (`DHTPIN 4` in the firmware)
- **Board**: NodeMCU (ESP8266)
- **Connection**: USB serial at 74880 baud

### Firmware (PlatformIO)

`dht22_PIO/` holds the PlatformIO project of the NodeMCU firmware (`src/dht_driver.ino`, environment `nodemcuv2`). About once per second it reads the sensor and prints `{temperature:<°C>, humidity:<%>}`, or `ERROR: Fail reading DHT22` when the reading fails.

Requirements:
- PlatformIO, which installs the `espressif8266` platform itself
- Adafruit "DHT sensor library" and "Adafruit Unified Sensor" (`lib_deps` in `platformio.ini`)
- With the Arduino IDE instead: ESP8266 board support (add `http://arduino.esp8266.com/stable/package_esp8266com_index.json` in File → Preferences → Additional Board Manager URLs, then install ESP8266)

## ROS node

`scripts/dht22_node.py` (node `dht22`) reads the serial lines and publishes each reading on `/dht22/data` (`~/data`), stamped with the host time at reception. Without a configured port it looks for a USB serial chip common on ESP8266 boards (CH340, CP2102, FTDI FT232, CH9102) and then in `dmesg`. After a serial error it reconnects every `retry_interval` seconds; lines with `ERROR` are logged as warnings and not published.

### Launch

```bash
ros2 launch temperature_driver dht22.launch.py
```

| Launch argument | Default | Description |
|-----------------|---------|-------------|
| `port` | `$DHT22_PORT` (empty → auto-detect) | USB serial port |
| `baudrate` | `74880` | serial baud rate |
| `frame_id` | `dht22_link` | `frame_id` of the messages |

The launch also sets the node parameter `retry_interval` to `5.0` s. On HITOS, `hitos_setup/launch/sensors.launch.py` passes `port` from `HITOS_DHT22_PORT` (default `/dev/ttyUSB0`).

### Message

`msg/TemperatureHumidity.msg`: `std_msgs/Header header`, `float32 temperature` (°C) and `float32 humidity` (relative humidity, %).
