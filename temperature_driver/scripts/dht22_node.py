#!/usr/bin/env python3
"""
ROS node for reading temperature and humidity from ESP8266 + DHT22 via serial.

The port is ~port (launch: $DHT22_PORT, a /dev/serial/by-id link) or, when
empty, the first USB serial adapter with the USB id of an ESP8266 board's
bridge chip. The FTDI FT232 (0403:6001) is not one of them: the UM7 IMU of the
Husky uses it, and opening another device's port changes its baud rate. When
no port is found the node logs an ERROR and keeps looking.
"""

import rospy
import serial
import serial.tools.list_ports
import re
from temperature_driver.msg import TemperatureHumidity
try:
    from multiespectral_acquire.version_info import version_line
except ImportError as e:  # helper missing: log it, keep measuring
    def version_line(name, error=str(e)):
        return '%s (version unknown: %s)' % (name, error)


# USB VID:PID of the bridge chips of ESP8266 boards. Not the FTDI FT232
# (0403:6001): the UM7 IMU uses it.
ESP8266_USB_IDS = [
    (0x1A86, 0x7523),  # CH340 (the NodeMCU of the Husky)
    (0x10C4, 0xEA60),  # CP2102
    (0x1A86, 0x55D4),  # CH9102
]


def find_esp8266_port():
    """
    Auto-detect the ESP8266 serial port by USB VID:PID.
    Returns the device path or None if not found. (No guess from old kernel
    messages: a ttyUSB number seen there may belong to another device now.)
    """
    found = [p for p in serial.tools.list_ports.comports() if (p.vid, p.pid) in ESP8266_USB_IDS]
    if not found:
        return None
    if len(found) > 1:
        rospy.logwarn(f"Several ESP8266-like serial adapters: {[p.device for p in found]}; using "
                      f"{found[0].device} (set ~port / DHT22_PORT to choose)")
    rospy.loginfo(f"Found ESP8266 on {found[0].device} ({found[0].description})")
    return found[0].device


def parse_sensor_data(line):
    """
    Parse the JSON-like format: {temperature:XX.XX, humidity:YY.YY}
    Returns (temperature, humidity) tuple or None if parsing fails.
    """
    # Match the format from the ESP8266
    pattern = r'\{temperature:\s*([-\d.]+),\s*humidity:\s*([-\d.]+)\}'
    match = re.match(pattern, line.strip())
    
    if match:
        try:
            temp = float(match.group(1))
            hum = float(match.group(2))
            return (temp, hum)
        except ValueError:
            return None
    return None


class DHT22Node:
    def __init__(self):
        rospy.init_node('dht22', anonymous=False)
        rospy.loginfo(version_line('temperature_driver'))
        
        # Parameters
        self.port = rospy.get_param('~port', '')  # Empty = auto-detect
        self.baudrate = rospy.get_param('~baudrate', 74880)
        self.frame_id = rospy.get_param('~frame_id', 'dht22_link')
        self.retry_interval = rospy.get_param('~retry_interval', 5.0)
        
        # Publisher
        self.pub = rospy.Publisher('~data', TemperatureHumidity, queue_size=10)
        
        self.serial = None
        
    def connect(self):
        """Establish serial connection, with auto-detection if needed."""
        port = self.port
        
        if not port:
            port = find_esp8266_port()
            if not port:
                ids = ', '.join('%04x:%04x' % i for i in ESP8266_USB_IDS)
                rospy.logerr_throttle(60.0, f"No DHT22 board found (no serial adapter with USB id {ids}); set "
                                            f"~port (DHT22_PORT). Retrying every {self.retry_interval:.0f} s")
                return False
        
        try:
            self.serial = serial.Serial(
                port=port,
                baudrate=self.baudrate,
                timeout=2.0
            )
            rospy.loginfo(f"Connected to {port} @ {self.baudrate} baud")
            return True
        except serial.SerialException as e:
            rospy.logerr_throttle(60.0, f"Failed to open {port}: {e}. Retrying every {self.retry_interval:.0f} s")
            return False

    def disconnect(self):
        """Close the port (also after an error, so it is not left open)."""
        if self.serial is not None:
            try:
                self.serial.close()
            except Exception as e:
                rospy.logwarn(f"Closing {self.serial.port}: {e}")
            self.serial = None
    
    def run(self):
        """Main loop: read serial data and publish."""
        rate = rospy.Rate(10)  # Check at 10Hz, sensor sends at 1Hz
        
        while not rospy.is_shutdown():
            # Try to connect if not connected
            if self.serial is None or not self.serial.is_open:
                if not self.connect():
                    rospy.sleep(self.retry_interval)
                    continue
            
            try:
                if self.serial.in_waiting > 0:
                    line = self.serial.readline().decode('utf-8', errors='ignore')
                    
                    # Skip debug/status messages
                    if 'ERROR' in line or '===' in line or 'Ready' in line:
                        rospy.logdebug(f"ESP8266: {line.strip()}")
                        continue
                    
                    data = parse_sensor_data(line)
                    if data:
                        msg = TemperatureHumidity()
                        msg.header.stamp = rospy.Time.now()
                        msg.header.frame_id = self.frame_id
                        msg.temperature = data[0]
                        msg.humidity = data[1]
                        self.pub.publish(msg)
                        rospy.logdebug(f"T={data[0]:.1f}°C, H={data[1]:.1f}%")
                        
            except serial.SerialException as e:
                rospy.logerr(f"Serial error: {e}; closing the port and reconnecting")
                self.disconnect()
                rospy.sleep(self.retry_interval)
            except Exception as e:
                rospy.logerr(f"Unexpected error: {e}")
            
            rate.sleep()
        
        self.disconnect()


if __name__ == '__main__':
    try:
        node = DHT22Node()
        node.run()
    except rospy.ROSInterruptException:
        pass
