import struct
import threading
import socket
import queue
from time import monotonic
from pathlib import Path

from logger import Logger

from parser import parse_telemetry_header, parse_telecommand_header, get_variable

class TelemetryLink:
    def __init__(self, telemetry_queue:queue.Queue, telecommand_queue:queue.Queue):
        self.telemetry_queue = telemetry_queue
        self.telecommand_queue = telecommand_queue

        self.is_running = False
        self.sock: socket.SocketType | None = None
        self.thread: threading.Thread | None = None

        self.wdt_last_packet = monotonic()
        self.WDT_TIMEOUT = 1.0

        # get packet info
        base_dir = Path(__file__).resolve().parent
        header_path = (base_dir / "../../firmware/lib/tmtc/tmtc.hpp").resolve()
        try:
            self.TM_MAGIC_BYTES, self.TM_PACKET_FORMAT, self.TM_PACKET_FIELDS = parse_telemetry_header(header_path)
        except Exception as e:
            Logger.error(f"<Parser> Fatal error processing telemetry header: {e}")
            exit()

        try:
            self.TC_MAGIC_BYTES, self.TC_PACKET_FORMAT, self.TC_PACKET_FIELDS, self.TC_ENUM = parse_telecommand_header(header_path)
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

    def connect(self, ip="192.168.4.1", port=8888):
        self.remote_addr = (ip, port)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.05)
        self.sock.bind(("0.0.0.0", port)) # broadcast rx

        self.is_running = True

        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

        return True, "Connect"

    def disconnect(self):
        self.is_running = False

        if self.sock:
            self.sock.close()

        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)

    def transmit(self, id, param):
        if not self.is_running: return False

        packet = {
            "id": id,
            "param": param
        }

        self.telecommand_queue.put(packet)

        return True

    def _loop(self):
        if self.sock is None: return

        while self.is_running:
            # TELECOMMAND
            try:
                while True:
                    tc = self.telecommand_queue.get_nowait()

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

                    self.sock.sendto(packet, self.remote_addr)

            except queue.Empty:
                pass

            # TELEMETRY
            try:
                data, addr = self.sock.recvfrom(1024)

                if len(data) < self.TM_PACKET_SIZE:
                    continue

                if len(data) != self.TM_PACKET_SIZE:
                    Logger.warning(f"invalid packet size: {len(data)} (expected {self.TM_PACKET_SIZE})")
                    continue

                # unpack binary packet
                unpacked_data = struct.unpack(self.TM_PACKET_FORMAT, data)

                # data to dict
                packet = dict(zip(self.TM_PACKET_FIELDS, unpacked_data))

                # validate MAGIC
                if "magic" in packet:
                    del packet["magic"]

                # update WDT
                now = monotonic()
                self.wdt_last_packet = now

                # Logger.debug(f"HZ = {1/(now - self.wdt_last_packet)}")

                # convert timestamp
                if "ut" in packet:
                    packet["ut"] /= 1000 # ms to s

                self.telemetry_queue.put(packet)

            except TimeoutError:
                pass

            except OSError:
                break

            except Exception as e:
                Logger.error(f"UDP reading failed: {e}")
                break

        self.is_running = False

        try:
            self.sock.close()
        except Exception:
            pass
