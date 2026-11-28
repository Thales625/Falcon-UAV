import struct
import threading
import queue
from time import sleep, monotonic
from pathlib import Path
from traceback import print_exc

from logger import Logger
from lora_serial import LoRaSerial
from widgets.packet_timeline import PacketType, PacketDirection

from parser import parse_telemetry_header, parse_telecommand_header, parse_teleconfig_header, get_variable

class TelemetryLink:
    def __init__(self, telemetry_queue:queue.Queue, telecommand_queue:queue.PriorityQueue):
        self.telemetry_queue = telemetry_queue
        self.telecommand_queue = telecommand_queue

        self.tc_sequence = 0
        self.tc_callbacks = []
        self.pause_tc_callback = False

        self.comm_callbacks = []

        self.thread: threading.Thread | None = None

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

        try:
            self.TCFG_MAGIC_SIZE, self.TCFG_MAGIC_BYTES, self.TCFG_PACKET_FORMAT, self.TCFG_PACKET_FIELDS, self.TCFG_ENUM = parse_teleconfig_header(header_path)
        except Exception as e:
            Logger.error(f"<Parser> Fatal error processing teleconfig header: {e}")
            exit()

        fixed_point_scale_str = get_variable(header_path, "FIXED_POINT_SCALE")
        if fixed_point_scale_str is None:
            Logger.error("<Parser> FIXED_POINT_SCALE define not found!")
            exit()
        self.FIXED_POINT_SCALE = float(fixed_point_scale_str.replace('f', ''))

        # get packet size
        self.TM_PACKET_SIZE   = struct.calcsize(self.TM_PACKET_FORMAT)
        self.TC_PACKET_SIZE   = struct.calcsize(self.TC_PACKET_FORMAT)
        self.TCFG_PACKET_SIZE = struct.calcsize(self.TCFG_PACKET_FORMAT)

        # LoRa serial connection
        def connect_callback(sucess:bool):
            if sucess:
                self.thread = threading.Thread(target=self.tmtc_task, daemon=True)
                self.thread.start()

        channel = get_variable(header_path, "TMTC_CHANNEL")
        address = get_variable(header_path, "TMTC_ADDRESS")
        air_data_rate = get_variable(header_path, "TMTC_AIR_DATA_RATE")
        self.lora_serial = LoRaSerial(address, channel, air_data_rate, baudrate=115200, subpacket=0xC0, power=0x00)
        self.lora_serial.set_connect_callback(connect_callback)

        # teleconfig
        self.tcfg_tx_packet = {
            "id": 0,
            "param": 0
        }

        # communication protocol
        self.window_time = int(get_variable(header_path, "DEFAULT_WINDOW_TIME"))/1000
        self.tx_interval = 40e-3

        # watchdog timer
        self.wdt_last_packet = monotonic()

    @property
    def running(self):
        return self.lora_serial.connected and self.lora_serial.running

    @property
    def watchdog_safe_time(self):
        return self.window_time * 2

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

    def connect(self, port:str):
        return self.lora_serial.connect(port)

    def disconnect(self):
        self.lora_serial.disconnect()

    def add_telecommand(self, id, param, priority=5):
        """
        Send telecommand to queue.
        """
        if not self.lora_serial.connected: return False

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

    def add_comm_callback(self, callback_func):
        self.comm_callbacks.append(callback_func)

    def transmit_TCFG(self, id, param):
        self.tcfg_tx_packet["id"] = id
        self.tcfg_tx_packet["param"] = param

    def tmtc_task(self):
        rx_buffer = bytearray()

        # transmit window
        window_start_time = monotonic()
        window_end_time = window_start_time + self.window_time
        last_window_start_time = window_start_time

        next_tx_time = window_start_time # next time to transmit
        next_window_time = None

        tx_interval = self.window_time / 2 # start in safe mode
        rtt = 100e-3 # interval between last tc and next tm
        GUARD_TIME = 50e-3

        while self.lora_serial.connected:
            if not self.lora_serial.running:
                sleep(0.2)
                continue

            now = monotonic()
            transmit_window_pending = True

            try:
                available = self.lora_serial.in_waiting
                if available: rx_buffer.extend(self.lora_serial.read(available))

                # receive (teleconfig or telecommand)
                while True: # process all buffer
                    # process teleconfig
                    tcfg_magic_index = rx_buffer.find(self.TCFG_MAGIC_BYTES)
                    tm_magic_index = rx_buffer.find(self.TM_MAGIC_BYTES)

                    if tcfg_magic_index != -1: # PROCESS TELECONFIG
                        del rx_buffer[:tcfg_magic_index] # discard bytes before magic

                        # expected packet size, including optional rssi
                        expected_size = self.TCFG_PACKET_SIZE + (1 if self.HAS_RSSI else 0)

                        if len(rx_buffer) < expected_size: break

                        raw_packet = bytes(rx_buffer[:expected_size])

                        if self.HAS_RSSI:
                            full_packet = raw_packet[:-1]
                            crc_data = raw_packet[self.TCFG_MAGIC_SIZE:-3]
                        else:
                            full_packet = raw_packet
                            crc_data = raw_packet[self.TCFG_MAGIC_SIZE:-2]

                        unpacked_data = struct.unpack(self.TCFG_PACKET_FORMAT, full_packet)
                        packet = dict(zip(self.TCFG_PACKET_FIELDS, unpacked_data))

                        del rx_buffer[:expected_size] # remove this packet from the buffer

                        # validate checksum
                        if packet["checksum"] == self.crc16(crc_data):
                            # print(f"Receive TCFG id={packet['id']} | param={packet['param']}")

                            # comm callbacks (rx tcfg)
                            for comm_callback in self.comm_callbacks:
                                comm_callback(id=packet["id"], direction=PacketDirection.RX, type=PacketType.TELECONFIG, time=now)

                            # process teleconfig
                            if packet["id"] == self.TCFG_ENUM["SET_W"]:
                                if self.tcfg_tx_packet["id"] == self.TCFG_ENUM["SET_W"] and self.tcfg_tx_packet["param"] == packet["param"]:
                                    next_window_time = self.tcfg_tx_packet["param"]/1000
                                    self.tcfg_tx_packet["id"] = self.TCFG_ENUM["ACK"]

                            # update watchdog
                            self.wdt_last_packet = now
                        else:
                            Logger.warning("TELECONFIG CHECKSUM UNMATCH")
                    elif tm_magic_index != -1: # PROCESS TELEMETRY
                        del rx_buffer[:tm_magic_index] # discard bytes before magic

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

                        del rx_buffer[:expected_size] # remove this packet from the buffer

                        # validate checksum
                        if packet["checksum"] == self.crc16(crc_data):
                            del packet["magic"] # remove magic from packet
                            del packet["checksum"] # remove checksum from packet

                            # comm callbacks (rx telemetry)
                            for comm_callback in self.comm_callbacks:
                                comm_callback(id=0, direction=PacketDirection.RX, type=PacketType.TELEMETRY, time=now)

                            if self.HAS_RSSI: packet["rssi"] = raw_packet[-1] - 256 # convert rssi
                            self.wdt_last_packet = now # update watchdog
                            packet["ut"] /= 1000 # convert timestamp

                            self.telemetry_queue.put(packet) # add packet to queue
                        else:
                            Logger.warning("TELEMETRY CHECKSUM UNMATCH")
                    else:
                        # preserve possible partial magic sequence
                        keep = min(self.TM_MAGIC_SIZE, self.TCFG_MAGIC_SIZE) - 1
                        if len(rx_buffer) > keep: del rx_buffer[:-keep]
                        break

                    # handle transmit window
                    if transmit_window_pending:
                        tx_interval = self.tx_interval

                        # compute RTT
                        now = monotonic()
                        new_rtt = now - last_window_start_time - self.window_time
                        rtt = 0.9*rtt + 0.1*new_rtt
                        if rtt > 1.0: rtt = 1.0
                        elif rtt < 0: rtt = 0

                        # define transmit window times
                        last_window_start_time = window_start_time
                        window_start_time = now
                        window_end_time = window_start_time + self.window_time
                        next_tx_time = window_start_time

                    transmit_window_pending = False

                    # print(f"I ({monotonic()*1000:.0f}) TM: {rtt*1000:.0f}")

                # TRANSMIT
                now = monotonic()
                if now >= window_start_time:
                    if now >= window_end_time: # close window
                        # if transmitted tcfg is an ack it can stop
                        if self.tcfg_tx_packet["id"] == self.TCFG_ENUM["ACK"]:
                            self.tcfg_tx_packet["id"] = 0
                            self.tcfg_tx_packet["param"] = 0

                        if next_window_time is not None:
                            self.window_time = next_window_time
                            next_window_time = None

                        # timeout
                        last_window_start_time = window_start_time
                        window_start_time = window_end_time + rtt + GUARD_TIME
                        window_end_time += rtt + self.window_time
                        next_tx_time = window_start_time

                    elif now >= next_tx_time: # transmit time
                        packet = None

                        if self.tcfg_tx_packet["id"] != 0: # transmit teleconfig
                            # create TCFG packet
                            values = []
                            for field in self.TCFG_PACKET_FIELDS:
                                if field == "magic":
                                    values.append(int.from_bytes(self.TCFG_MAGIC_BYTES, byteorder="little"))
                                else:
                                    value = self.tcfg_tx_packet.get(field, 0)
                                    if isinstance(value, float):
                                        value = int(value * self.FIXED_POINT_SCALE)
                                    elif isinstance(value, bytes):
                                        value = int.from_bytes(value, byteorder="little", signed=True)
                                    values.append(value)

                            packet = struct.pack(self.TCFG_PACKET_FORMAT, *values)
                            payload_bytes = packet[self.TCFG_MAGIC_SIZE:-2]
                            calculated_crc = self.crc16(payload_bytes)

                            values[self.TCFG_PACKET_FIELDS.index("checksum")] = calculated_crc
                            packet = struct.pack(self.TCFG_PACKET_FORMAT, *values)

                            # comm callbacks
                            for comm_callback in self.comm_callbacks:
                                comm_callback(id=self.tcfg_tx_packet["id"], direction=PacketDirection.TX, type=PacketType.TELECONFIG, time=now)

                            # print(f"Transmit TCFG id={self.tcfg_tx_packet['id']} | param={self.tcfg_tx_packet['param']}")
                        else: # transmit telecommand
                            tc = None
                            try:
                                # get tc from queue
                                priority, sequence, tc = self.telecommand_queue.get_nowait()
                            except queue.Empty:
                                if not self.pause_tc_callback:
                                    # get tc from callbacks
                                    for callback in self.tc_callbacks:
                                        if now > callback["last_run"] + callback["target_interval"]:
                                            tc = callback["func"]()
                                            callback["interval"] = now - callback["last_run"]
                                            callback["last_run"] = now
                                            break

                            if tc is not None:
                                # print(f"I ({monotonic()*1000:.0f}) TC: id={tc['id']}")

                                # comm callbacks
                                for comm_callback in self.comm_callbacks:
                                    comm_callback(id=tc["id"], direction=PacketDirection.TX, type=PacketType.TELECOMMAND, time=now)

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

                        if packet is not None:
                            # transmit packet
                            self.lora_serial.write(packet)

                            # update next transmission time
                            next_tx_time = now + tx_interval

            except OSError:
                break

            except Exception as e:
                print_exc()
                Logger.error(f"serial communication failed: {e}")
                break

            sleep(0.005)

        self.lora_serial.disconnect()