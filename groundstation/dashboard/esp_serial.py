import serial
from serial.tools import list_ports
from serial.serialutil import SerialException
from time import sleep
from traceback import print_exc

from logger import Logger

class ESPSerialPort:
    in_use_ports = []

    def __init__(self, baudrate=115200, reset=True, connect_callback=lambda status: None, disconnect_callback=lambda: None):
        self.connect_callback = connect_callback
        self.disconnect_callback = disconnect_callback

        self.port = None
        self.baudrate = baudrate
        self.serial_port = serial.Serial()
        self.serial_port.timeout = 0
        # self.serial_port.write_timeout = 0

        self.reset = reset

    @property
    def connected(self):
        if not self.serial_port:
            return False
        return self.serial_port.is_open

    @property
    def in_waiting(self):
        return self.serial_port.in_waiting

    @staticmethod
    def get_available_ports():
        return [port.device for port in list_ports.comports() if port.vid is not None and not port.device in __class__.in_use_ports]

    def connect(self, port:str):
        if port in __class__.in_use_ports:
            return False, f"Port {port} already in use"

        try:
            self.serial_port.port = port
            self.serial_port.open()

            # fix linux bug
            self.serial_port.baudrate = 9600
            sleep(0.05)
            self.serial_port.baudrate = self.baudrate

            # reset esp
            if self.reset:
                self.serial_port.dtr = False
                self.serial_port.rts = True
                sleep(0.1)
                self.serial_port.dtr = False
                self.serial_port.rts = False

            # wait for boot
            sleep(0.4)

            # flush buffer
            self.serial_port.reset_input_buffer()
            self.serial_port.reset_output_buffer()

            self.port = port
            __class__.in_use_ports.append(port)

            self.connect_callback(True)
            return True, "Connected"
        except Exception as e:
            self.connect_callback(False)
            self.disconnect()
            return False, f"Failed to connect: {e}"

    def disconnect(self):
        self.disconnect_callback()
        if self.connected:
            try:
                self.serial_port.close()
            except OSError:
                pass
        try:
            __class__.in_use_ports.remove(self.port)
        except ValueError:
            pass
        self.port = None

    def read(self, size:int=1):
        try:
            return self.serial_port.read(size)
        except SerialException as e:
            return None

    def write(self, data:Buffer) -> int|None:
        try:
            return self.serial_port.write(data)
        except SerialException as e:
            print_exc()
            Logger.error("ESP Serial communication")
            return None

