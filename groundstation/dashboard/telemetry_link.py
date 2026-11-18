import struct
import threading
import serial
import serial.tools.list_ports
import queue
from time import sleep, monotonic
from pathlib import Path

from logger import Logger

from parser import parse_telemetry_header, parse_telecommand_header, get_variable

class TelemetryLink:
    def __init__(self, telemetry_queue:queue.Queue, telecommand_queue:queue.PriorityQueue):
        self.telemetry_queue = telemetry_queue
        self.telecommand_queue = telecommand_queue

        self.tc_sequence = 0
        self.tc_callbacks = []

        self.is_running = False
        self.serial_port = serial.Serial()
        self.serial_port.timeout = 0
        self.thread: threading.Thread | None = None

        self.wdt_last_packet = monotonic()
        self.WDT_TIMEOUT = 1.0

        self.HAS_RSSI = True

        # get packet info
        base_dir = Path(__file__).resolve().parent
        header_path = (base_dir / "../../firmware/lib/tmtc/tmtc.hpp").resolve()
        try:
            self.TM_MAGIC_SIZE, self.TM_MAGIC_BYTES, self.TM_PACKET_FORMAT, self.TM_PACKET_FIELDS = parse_telemetry_header(header_path)
        except Exception as e:
            Logger.error(f"<Parser> Fatal error processing telemetry header: {e}")
            exit()

        try:
            self.TC_MAGIC_SIZE, self.TC_MAGIC_BYTES, self.TC_PACKET_FORMAT, self.TC_PACKET_FIELDS, self.TC_ENUM = parse_telecommand_header(header_path)
        except Exception as e:
            Logger.error(f"<Parser> Fatal error processing telecommand header: {e}")
            exit()

        fixed_point_scale_str = get_variable(header_path, "FIXED_POINT_SCALE")
        if fixed_point_scale_str is None:
            Logger.error("<Parser> FIXED_POINT_SCALE define not found!")
            exit()
        self.FIXED_POINT_SCALE = float(fixed_point_scale_str.replace('f', ''))

        # get packet size
        self.TM_PACKET_SIZE = struct.calcsize(self.TM_PACKET_FORMAT)
        self.TC_PACKET_SIZE = struct.calcsize(self.TC_PACKET_FORMAT)

    @staticmethod
    def crc16(data: bytes) -> int:
        crc = 0xFFFF
        for byte in data:
            crc ^= (byte << 8)
            for _ in range(8):
                if crc & 0x8000:
                    crc = ((crc << 1) ^ 0x1021) & 0xFFFF
                else:
                    crc = (crc << 1) & 0xFFFF
        return crc

    @staticmethod
    def get_available_ports():
        return [port.device for port in serial.tools.list_ports.comports() if port.vid is not None]

    def connect(self, port, baudrate=115200):
        try:
            self.serial_port.port = port
            self.serial_port.baudrate = baudrate

            self.serial_port.dtr = False
            self.serial_port.rts = False

            self.serial_port.open()

            # fix linux bug
            self.serial_port.baudrate = 9600
            sleep(0.05)
            self.serial_port.baudrate = baudrate

            # reset esp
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

            self.is_running = True
            self.thread = threading.Thread(target=self.tmtc_task, daemon=True)
            self.thread.start()

            return True, "Connected"
        except Exception as e:
            self.disconnect()
            return False, f"Failed to connect: {e}"

    def disconnect(self):
        self.is_running = False

        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)

        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()

    def transmit(self, id, param, priority=5):
        if not self.is_running: return False

        packet = {
            "id": id,
            "param": param
        }

        if self.tc_sequence > 5000: self.tc_sequence = 0
        self.telecommand_queue.put((-priority, self.tc_sequence, packet))
        self.tc_sequence += 1

        return True

    def add_tc_callback(self, callback_func, target_interval, name="callback_func", priority=5):
        self.tc_callbacks.append({
            "name": name,
            "func": callback_func,
            "interval": None,
            "target_interval": target_interval,
            "last_run": 0.,
            "priority": priority
        })

        # sort by priority
        self.tc_callbacks.sort(key=lambda item: item["priority"], reverse=True)

    def tmtc_task(self):
        rx_buffer = bytearray()

        # transmit window
        last_tm_time = None
        tm_interval = 0.0 # initial telemetry interval

        window_start_time = 0.0
        window_end_time = 0.0
        GUARD_TIME = 0.1

        next_tc_time = None # time to transmit next TC
        TC_INTERVAL = 0.04

        while self.is_running and self.serial_port.is_open:
            now = monotonic()
            transmit_window_pending = True

            # debug
            # print health
            '''
            for callback in self.tc_callbacks:
                interval = callback["interval"]
                if interval is None or interval <= 0: interval = 0.01
                print(f"name: {callback['name']} | freq: {1/interval}")
            print("=================")
            '''
            # DEBUG

            try:
                # TELEMETRY
                available = self.serial_port.in_waiting
                if available: rx_buffer.extend(self.serial_port.read(available))
                while True:
                    magic_index = rx_buffer.find(self.TM_MAGIC_BYTES)

                    if magic_index < 0:
                        # preserve possible partial magic sequence
                        keep = self.TM_MAGIC_SIZE - 1
                        if len(rx_buffer) > keep: del rx_buffer[:-keep]
                        break

                    # discard bytes before magic
                    if magic_index > 0: del rx_buffer[:magic_index]

                    # expected packet size, including optional rssi
                    expected_size = self.TM_PACKET_SIZE + (1 if self.HAS_RSSI else 0)

                    if len(rx_buffer) < expected_size: break

                    raw_packet = bytes(rx_buffer[:expected_size])

                    if self.HAS_RSSI:
                        full_packet = raw_packet[:-1]
                        crc_data = raw_packet[self.TM_MAGIC_SIZE:-3]
                    else:
                        full_packet = raw_packet
                        crc_data = raw_packet[self.TM_MAGIC_SIZE:-2]

                    unpacked_data = struct.unpack(self.TM_PACKET_FORMAT, full_packet)

                    packet = dict(zip(self.TM_PACKET_FIELDS, unpacked_data))

                    # validate checksum
                    if packet["checksum"] != self.crc16(crc_data):
                        Logger.warning("CHECKSUM UNMATCH!")
                        # advance one byte and attempt synchronization again
                        del rx_buffer[0]
                        continue

                    # valid packet

                    # handle transmit window
                    if transmit_window_pending and last_tm_time is not None:
                        # update telemetry interval
                        new_tm_interval = now - last_tm_time
                        if new_tm_interval > tm_interval:
                            # slow descent
                            tm_interval = 0.98*tm_interval + 0.02*new_tm_interval
                        else:
                            # fast recovery
                            tm_interval = 0.5*tm_interval + 0.5*new_tm_interval

                        # define transmit window times
                        window_start_time = now
                        window_end_time = window_start_time + tm_interval - GUARD_TIME
                        next_tc_time = now

                        print(f"{now:.4f} / Open  window \\")
                        print(f"       {1/(tm_interval if tm_interval != 0. else 0.01):.4f} Hz")
                    else:
                        print("OTHER")

                    last_tm_time = now
                    transmit_window_pending = False

                    # remove it from the buffer
                    del rx_buffer[:expected_size]

                    del packet["magic"]
                    del packet["checksum"]

                    # convert rssi
                    if self.HAS_RSSI: packet["rssi"] = raw_packet[-1] - 256

                    # update watchdog
                    self.wdt_last_packet = now

                    # convert timestamp
                    packet["ut"] /= 1000

                    self.telemetry_queue.put(packet)

                # TELECOMMAND
                if next_tc_time is not None and now >= window_start_time:
                    if now >= window_end_time:
                        # close window
                        next_tc_time = None
                        print(f"{now:.4f} \\ Close window /\n")
                    elif now >= next_tc_time:
                        # get TC
                        tc = None
                        try:
                            # get tc from queue
                            priority, sequence, tc = self.telecommand_queue.get_nowait()
                        except queue.Empty:
                            # get tc from callbacks
                            for callback in self.tc_callbacks:
                                if now > callback["last_run"] + callback["target_interval"]:
                                    tc = callback["func"]()
                                    callback["interval"] = now - callback["last_run"]
                                    callback["last_run"] = now
                                    break

                        if tc is not None:
                            print(f"{now:.4f}     id: {tc['id']}")

                            # treat TC packet
                            values = []
                            for field in self.TC_PACKET_FIELDS:
                                if field == "magic":
                                    values.append(int.from_bytes(self.TC_MAGIC_BYTES, byteorder="little"))
                                else:
                                    value = tc.get(field, 0)
                                    if isinstance(value, float):
                                        value = int(value * self.FIXED_POINT_SCALE)
                                    elif isinstance(value, bytes):
                                        value = int.from_bytes(value, byteorder="little", signed=True)
                                    values.append(value)

                            packet = struct.pack(self.TC_PACKET_FORMAT, *values)
                            payload_bytes = packet[self.TC_MAGIC_SIZE:-2]
                            calculated_crc = self.crc16(payload_bytes)

                            values[self.TC_PACKET_FIELDS.index("checksum")] = calculated_crc
                            packet = struct.pack(self.TC_PACKET_FORMAT, *values)

                            # transmit
                            self.serial_port.write(packet)

                            # update next TC transmit time
                            next_tc_time = now + TC_INTERVAL

            except OSError:
                break

            except Exception as e:
                Logger.error(f"serial communication failed: {e}")
                break

            sleep(0.005)

        self.is_running = False
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
