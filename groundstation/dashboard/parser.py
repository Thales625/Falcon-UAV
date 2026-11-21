import CppHeaderParser
import struct

from logger import Logger

type_map = {
    "uint32_t": 'I',
    "uint16_t": 'H',
    "uint8_t": 'B',
    "int32_t": 'i',
    "int16_t": 'h',
    "int8_t": 'b',
    "float": 'f',
    "double": 'd'
}

byte_order = "<" # little endian

def _get_define(defines, field):
    for define in defines:
        if define.startswith(field):
            return define.replace(field, "").split("//")[0].strip()

def get_define(filepath, define_name):
    header = CppHeaderParser.CppHeader(filepath)
    return _get_define(header.defines, define_name)


def _get_variable(variables, name):
    for variable in variables:
        if variable["name"].startswith(name):
            return variable["defaultValue"]

def get_variable(filepath, variable_name):
    header = CppHeaderParser.CppHeader(filepath)
    return _get_variable(header.variables, variable_name)


def _get_enum(enums, enum_name):
    for enum in enums:
        if enum["name"] == enum_name:
            result = {}

            for value in enum["values"]:
                result[value["name"]] = value["value"]

            return result
    raise ValueError(f"Enum {enum_name} not found")

def parse_flight_phases(filepath):
    header = CppHeaderParser.CppHeader(filepath)

    # get enum values
    enum = _get_enum(header.enums, "FlightPhase")

    return enum

def parse_telecommand_header(filepath):
    header = CppHeaderParser.CppHeader(filepath)

    # get magic value
    magic_var = next((k for k in header.variables if k["name"] == "TELECOMMAND_MAGIC"), None)
    if magic_var is None:
        raise ValueError("TELECOMMAND_MAGIC not found")
    magic_val = int(magic_var["defaultValue"], 16)

    # get payload struct
    payload_struct_data = header.classes.get("telecommand_payload_t")
    if not payload_struct_data: raise ValueError("Struct telecommand_payload_t was not found.")

    # get packet struct
    packet_struct_data = header.classes.get("telecommand_packet_t")
    if not packet_struct_data: raise ValueError("Struct telecommand_packet_t was not found.")

    fmt = byte_order
    fields = []

    for prop in packet_struct_data["properties"]["public"]:
        c_type = prop["type"]
        c_name = prop["name"]

        if c_type == "telecommand_payload_t":
            for payload_prop in payload_struct_data["properties"]["public"]:
                payload_c_type = payload_prop["type"]
                payload_c_name = payload_prop["name"]

                if payload_c_type in type_map:
                    array_size = int(payload_prop["array_size"]) if "array_size" in payload_prop else 1
                    if array_size > 1:
                        fmt += type_map[payload_c_type] * array_size
                        fields.extend([f"{payload_c_name}[{i}]" for i in range(array_size)])
                    else:
                        fmt += type_map[payload_c_type]
                        fields.append(payload_c_name)
                else:
                    Logger.error(f"{payload_c_type} not found!")

        elif c_type in type_map:
            fmt += type_map[c_type]
            fields.append(c_name)

    magic_format = fmt[fields.index("magic") + 1]
    magic_bytes = struct.pack("<"+magic_format, magic_val)
    magic_size = struct.calcsize(magic_format)

    tc_enum = _get_enum(header.enums, "TelecommandID")

    return magic_size, magic_bytes, fmt, fields, tc_enum

def parse_telemetry_header(filepath):
    header = CppHeaderParser.CppHeader(filepath)

    # get magic value
    magic_var = next((k for k in header.variables if k["name"] == "TELEMETRY_MAGIC"), None)
    if magic_var is None:
        raise ValueError("TELEMETRY_MAGIC not found")
    magic_val = int(magic_var["defaultValue"], 16)

    # get payload struct
    payload_struct_data = header.classes.get("telemetry_payload_t")
    if not payload_struct_data: raise ValueError("Struct telemetry_payload_t was not found.")

    # get packet struct
    packet_struct_data = header.classes.get("telemetry_packet_t")
    if not packet_struct_data: raise ValueError("Struct telemetry_packet_t was not found.")

    fmt = byte_order
    fields = []

    for prop in packet_struct_data["properties"]["public"]:
        c_type = prop["type"]
        c_name = prop["name"]

        if c_type == "telemetry_payload_t":
            for payload_prop in payload_struct_data["properties"]["public"]:
                payload_c_type = payload_prop["type"]
                payload_c_name = payload_prop["name"]

                if payload_c_type in type_map:
                    array_size = int(payload_prop["array_size"]) if "array_size" in payload_prop else 1
                    if array_size > 1:
                        fmt += type_map[payload_c_type] * array_size
                        fields.extend([f"{payload_c_name}[{i}]" for i in range(array_size)])
                    else:
                        fmt += type_map[payload_c_type]
                        fields.append(payload_c_name)
                else:
                    Logger.error(f"{payload_c_type} not found!")

        elif c_type in type_map:
            fmt += type_map[c_type]
            fields.append(c_name)

    magic_format = fmt[fields.index("magic") + 1]
    magic_bytes = struct.pack("<"+magic_format, magic_val)
    magic_size = struct.calcsize(magic_format)

    return magic_size, magic_bytes, fmt, fields

def parse_teleconfig_header(filepath):
    header = CppHeaderParser.CppHeader(filepath)

    # get magic value
    magic_var = next((k for k in header.variables if k["name"] == "TELECONFIG_MAGIC"), None)
    if magic_var is None:
        raise ValueError("TELECONFIG_MAGIC not found")
    magic_val = int(magic_var["defaultValue"], 16)

    # get payload struct
    payload_struct_data = header.classes.get("teleconfig_payload_t")
    if not payload_struct_data: raise ValueError("Struct teleconfig_payload_t was not found.")

    # get packet struct
    packet_struct_data = header.classes.get("teleconfig_packet_t")
    if not packet_struct_data: raise ValueError("Struct teleconfig_packet_t was not found.")

    fmt = byte_order
    fields = []

    for prop in packet_struct_data["properties"]["public"]:
        c_type = prop["type"]
        c_name = prop["name"]

        if c_type == "teleconfig_payload_t":
            for payload_prop in payload_struct_data["properties"]["public"]:
                payload_c_type = payload_prop["type"]
                payload_c_name = payload_prop["name"]

                if payload_c_type in type_map:
                    array_size = int(payload_prop["array_size"]) if "array_size" in payload_prop else 1
                    if array_size > 1:
                        fmt += type_map[payload_c_type] * array_size
                        fields.extend([f"{payload_c_name}[{i}]" for i in range(array_size)])
                    else:
                        fmt += type_map[payload_c_type]
                        fields.append(payload_c_name)
                else:
                    Logger.error(f"{payload_c_type} not found!")

        elif c_type in type_map:
            fmt += type_map[c_type]
            fields.append(c_name)

    magic_format = fmt[fields.index("magic") + 1]
    magic_bytes = struct.pack("<"+magic_format, magic_val)
    magic_size = struct.calcsize(magic_format)

    tc_enum = _get_enum(header.enums, "TeleconfigID")

    return magic_size, magic_bytes, fmt, fields, tc_enum

if __name__ == "__main__":
    # telemetry
    tmtc_path = "../../firmware/lib/tmtc/tmtc.hpp"
    tm_magic_size, tm_magic_bytes, tm_fmt, tm_fields = parse_telemetry_header(tmtc_path)
    Logger.debug("TELEMETRY")
    Logger.debug(tm_magic_bytes)
    Logger.debug(tm_fmt)
    Logger.debug(tm_fields)

    # telecommand
    tc_magic_size, tc_magic_bytes, tc_fmt, tc_fields, tc_enum = parse_telecommand_header(tmtc_path)
    Logger.debug("TELECOMMAND")
    Logger.debug(tc_magic_bytes)
    Logger.debug(tc_fmt)
    Logger.debug(tc_fields)
    Logger.debug(tc_enum)

    # teleconfig
    tcfg_magic_size, tcfg_magic_bytes, tcfg_fmt, tcfg_fields, tcfg_enum = parse_teleconfig_header(tmtc_path)
    Logger.debug("TELECOMMAND")
    Logger.debug(tcfg_magic_bytes)
    Logger.debug(tcfg_fmt)
    Logger.debug(tcfg_fields)
    Logger.debug(tcfg_enum)