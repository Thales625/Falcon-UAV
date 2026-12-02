from time import sleep
import struct

from serial.serialutil import PortNotOpenError, SerialException

from logger import Logger
from serial_port import SerialPort

class Controller(SerialPort):
    def __init__(self):
        super().__init__(baudrate=9600, reset_on_connect=False)

    def write(self, value):
        if not self.connected: return

        try:
            if isinstance(value, float):
                super().write(struct.pack('<f', value))
            elif isinstance(value, int):
                super().write(bytes([value]))
        except SerialException:
            self.disconnect()
            return

    def request_package(self) -> tuple[float, float, float]:
        if not self.connected: return None

        data = []
        try:
            for axis in (0, 1, 2):
                self.write(axis)

                raw_bytes = self.read(4)

                if raw_bytes is None or len(raw_bytes) != 4:
                    Logger.warning("Controller: Package timeout")
                    return None

                value = struct.unpack("<f", raw_bytes)[0]

                if axis == 2 and not (0.0 <= value <= 1.0): # thruster
                    Logger.warning(f"Controller: Package thruster invalid value <{value}>")
                    return None
                elif not (-1.0 <= value <= 1.0): # joystick
                    Logger.warning(f"Controller: Package joystick invalid value <{value}>")
                    return None

                data.append(value)
        except PortNotOpenError:
            return None

        return data

    def request_joystick(self):
        if not self.connected: return None

        data = []
        for axis in (0, 1):
            self.write(axis)

            raw_bytes = self.read(4)

            if raw_bytes is None or len(raw_bytes) != 4:
                Logger.warning("Controller: Joystick timeout")
                return None

            value = struct.unpack("<f", raw_bytes)[0]

            if not (-1.0 <= value <= 1.0):
                Logger.warning(f"Controller: Joystick invalid value <{value}>")
                return None

            data.append(value)
        return data

    def request_thruster(self) -> float|None:
        if not self.connected: return None

        self.write(2)

        raw_bytes = self.read(4)

        if raw_bytes is None or len(raw_bytes) != 4:
            Logger.warning("Controller: Thruster timeout")
            return None

        value = struct.unpack("<f", raw_bytes)[0]

        if not (0.0 <= value <= 1.0):
            Logger.warning(f"Controller: Thruster invalid value <{value}>")
            return None

        return value


if __name__ == "__main__":
    from time import sleep

    joy = Controller()

    if joy.connect("/dev/ttyUSB0"):
        try:
            while True:
                print(joy.request_thruster())
                # print(joy.request_package())
                sleep(0.02)

        except KeyboardInterrupt:
            joy.disconnect()
