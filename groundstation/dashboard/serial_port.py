import serial
from serial.tools import list_ports
from time import sleep, monotonic

class SerialPort(serial.Serial):
    in_use_ports = []

    def __init__(self, baudrate=115200, reset_on_connect=True, **kwargs):
        super().__init__(**kwargs)

        self.target_baudrate = baudrate
        self.reset_on_connect = reset_on_connect

        self.connect_callback = lambda status: None
        self.disconnect_callback = lambda: None

        self.port = None
        self.timeout = 0
        self.write_timeout = 0.5

    def set_connect_callback(self, callback_func):
        self.connect_callback = callback_func

    def set_disconnect_callback(self, callback_func):
        self.disconnect_callback = callback_func

    @property
    def connected(self):
        if not self: return False
        return self.is_open

    @staticmethod
    def get_available_ports():
        return [port.device for port in list_ports.comports() if port.vid is not None and not port.device in __class__.in_use_ports]

    def connect(self, port:str):
        if port in __class__.in_use_ports:
            return False, f"Port {port} already in use"

        try:
            self.port = port
            self.baudrate = 9600
            self.open()

            # fix linux bug
            if self.target_baudrate != 9600:
                sleep(0.05)
                self.baudrate = self.target_baudrate

            # reset
            if self.reset_on_connect:
                self.dtr = False
                self.rts = True
                sleep(0.1)
                self.dtr = False
                self.rts = False

            # flush buffer
            self.reset_input_buffer()
            self.reset_output_buffer()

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
                self.close()
            except OSError:
                pass
        try:
            __class__.in_use_ports.remove(self.port)
        except ValueError:
            pass
        self.port = None

    def read_exact(self, size, timeout=2.0):
        data = bytearray()
        deadline = monotonic() + timeout

        while len(data) < size and monotonic() < deadline:
            chunk = self.read(size - len(data))
            data.extend(chunk)

        return bytes(data)