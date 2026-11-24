from time import sleep
import struct

from logger import Logger
from serial_port import SerialPort

class Joystick:
    def __init__(self):
        self.esp_serial = SerialPort(baudrate=9600, reset_on_connect=False)

    def connect(self, port:str):
        return self.esp_serial.connect(port)

    def disconnect(self):
        self.esp_serial.disconnect()

    def serial_write_to_esp(self, value):
        if not self.esp_serial.connected: return

        if isinstance(value, float):
            self.esp_serial.write(struct.pack('<f', value))
        elif isinstance(value, int):
            self.esp_serial.write(bytes([value]))

    def request_package(self):
        if not self.esp_serial.connected: return None

        data = []
        for axis in (0, 1):
            self.serial_write_to_esp(axis)

            raw_bytes = self.esp_serial.read(4)

            if raw_bytes is None or len(raw_bytes) != 4:
                Logger.warning("Joystick: Timeout")
                return None

            value = struct.unpack("<f", raw_bytes)[0]

            if not (-1.0 <= value <= 1.0):
                Logger.warning(f"Joystick: Invalid value <{value}>")
                return None

            data.append(value)
        return data

if __name__ == "__main__":
    from time import sleep

    joy = Joystick()

    if joy.connect():
        try:
            while True:
                print(joy.request_package())
                sleep(0.02)

        except KeyboardInterrupt:
            joy.disconnect()
