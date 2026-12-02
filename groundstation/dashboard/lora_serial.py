import serial
from time import monotonic, sleep
from pathlib import Path

from serial_port import SerialPort
from parser import parse_enum
from logger import Logger

# get UART baud rate in lora header
base_dir = Path(__file__).resolve().parent
header_path = (base_dir / "../../firmware/components/lora/lora.h").resolve()

baudrate_enum = {int(k.split("_")[-1]): v for k, v in parse_enum(header_path, "lora_uart_baud_t").items()}
air_data_rate_enum = parse_enum(header_path, "lora_air_data_rate_t")

class LoRaSerial(SerialPort):
    def __init__(self, address, channel, air_data_rate, baudrate=9600, subpacket=0xC0, power=0x02, **kwargs):
        super().__init__(
            baudrate=9600, reset_on_connect=False,
            bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE, timeout=0, write_timeout=1,
            rtscts=False, dsrdtr=False, **kwargs
        )

        self.lora_address = eval(address)
        self.lora_channel = eval(channel)
        self.lora_air_data_rate = 0x02 # default value
        if air_data_rate in air_data_rate_enum:
            self.lora_air_data_rate = air_data_rate_enum[air_data_rate]
        else:
            Logger.warning(f"Air data rate {air_data_rate} not found in lora header, using {self.lora_air_data_rate}")

        self.operation_baudrate = 9600
        self.lora_baudrate = 0x60 # default = 9600
        if baudrate != self.operation_baudrate:
            if baudrate in baudrate_enum:
                self.lora_baudrate = baudrate_enum[baudrate]
                self.operation_baudrate = baudrate
            else:
                Logger.warning(f"Baudrate {baudrate} not found in lora header, using {self.operation_baudrate}")

        '''
        POWER
        22 dBm = 0x00
        17 dBm = 0x01
        13 dBm = 0x02
        10 dBm = 0x03
        '''

        self.lora_power = power
        self.lora_subpacket = subpacket

        self.running = False

    def connect(self, port:str):
        # connect to serial
        success, message = super().connect(port)

        if not success: return success, message

        try:
            # configure LoRa
            Logger.debug("[LoRa] Entering configuration mode...")

            self.set_mode(True)

            self.reset_input_buffer()

            # set address
            address_high = (self.lora_address >> 8) & 0xFF
            address_low  =  self.lora_address & 0xFF

            reg0 = self.lora_baudrate | self.lora_air_data_rate # baudrate | air data rate
            reg1 = self.lora_subpacket | self.lora_power # sub-packet | power
            reg2 = self.lora_channel # channel
            reg3 = 1 << 7 # packet RSSI

            command = bytes([
                0xC2, # temporary write mode
                0x00, # start address
                0x06, # len
                address_high,
                address_low,
                reg0,
                reg1,
                reg2,
                reg3
            ])

            Logger.debug("[LoRa] Sending configuration:", command.hex(" "))

            self.write(command)
            self.flush()

            response = self.read_exact(9, timeout=2.0)

            Logger.debug("[LoRa] Configuration response:", response.hex(" "))

            expected = bytes([
                0xC1,
                0x00,
                0x06,
                address_high,
                address_low,
                reg0,
                reg1,
                reg2,
                reg3
            ])

            if response != expected:
                raise RuntimeError(f"Invalid LoRa configuration response: {response.hex(' ')}")

            Logger.info("[LoRa] Configuration successful!")

            # change host UART baudrate
            self.baudrate = self.operation_baudrate

            sleep(0.05)

            # enter normal operation mode
            Logger.debug("[LoRa] Entering normal mode...")

            self.set_mode(False)

            self.reset_input_buffer()

            Logger.info("[LoRa] Ready!")

            self.running = True

            return True, message
        except Exception as e:
            Logger.error(f"[LoRa] Configuration failed: {e}")
            self.disconnect()
            return False, str(e)

    def disconnect(self):
        self.running = False
        super().disconnect()

    def read_aux(self):
        return self.cts

    def wait_aux(self, expected=True, timeout=2.0):
        deadline = monotonic() + timeout

        while monotonic() < deadline:
            if self.read_aux() == expected: return
            sleep(0.001)

        raise TimeoutError("LoRa AUX timeout")

    def set_mode(self, config:bool):
        """
        config=True  -> M0=M1=1
        config=False -> M0=M1=0
        """

        self.rts = not bool(config)
        sleep(0.1)
        self.wait_aux(False)