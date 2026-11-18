from serial import Serial
from time import sleep
import struct

from serial.serialutil import SerialException

class Joystick:
    def __init__(self):
        self.enabled = False
        self.serial_port = None

    def connect(self, port="/dev/ttyUSB0", baud_rate=9600) -> bool:
        try:
            self.serial_port = Serial(port, baud_rate, timeout=0.2, write_timeout=0.2)

            '''
            # reset esp
            self.serial_port.dtr = False
            self.serial_port.rts = True
            sleep(0.1)
            self.serial_port.dtr = False
            self.serial_port.rts = False

            # wait for boot
            sleep(0.5)
            '''

            self.serial_port.reset_input_buffer()

            self.enabled = True
            return True
        except Exception as err:
            print("Joystick ERR:", err)
            self.enabled = False
            return False

    def disconnect(self):
        if self.serial_port is not None:
            self.serial_port.close()
            self.enabled = False

    def serial_write_to_esp(self, value):
        if not self.enabled: return

        try:
            if isinstance(value, float):
                self.serial_port.write(struct.pack('<f', value))
            elif isinstance(value, int):
                self.serial_port.write(bytes([value]))
        except SerialException as e:
            return

    def request_package(self):
        if not self.enabled: return None

        data = []
        for axis in (0, 1):
            self.serial_write_to_esp(axis)

            try:
                raw_bytes = self.serial_port.read(4)
            except SerialException as e:
                return None

            if len(raw_bytes) != 4:
                print("Joystick: Timeout!")
                return None

            value = struct.unpack("<f", raw_bytes)[0]

            if not (-1.0 <= value <= 1.0):
                print("Joystick: Invalid value!")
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
