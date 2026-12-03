#pragma once

#include <cstdint>  // IWYU pragma: keep

inline constexpr float FIXED_POINT_SCALE = 10000.0f;

inline constexpr uint32_t TELEMETRY_MAGIC   = 0x544C4D59; // "TLMY"
inline constexpr uint32_t TELECOMMAND_MAGIC = 0x54434D44; // "TCMD"
inline constexpr uint32_t TELECONFIG_MAGIC = 0x54434647; // "TCFG"

// FOR LORA
#include "lora.h"
inline constexpr auto TMTC_AIR_DATA_RATE = LORA_AIR_DATA_RATE_62500;
inline constexpr uint16_t TMTC_ADDRESS = 0x5554;
inline constexpr uint8_t TMTC_CHANNEL = 65;

// Communication coordenation
inline constexpr uint32_t DEFAULT_WINDOW_TIME = 440; // ms

// uplink
enum TelecommandID : uint8_t {
    DISARM = 0,
    ARM,
    SET_TARGET_ANG_VEL,
    SET_TARGET_THROTTLE,
};

struct __attribute__((packed)) telecommand_payload_t {
    uint8_t id;
    int32_t param;
};

struct __attribute__((packed)) telecommand_packet_t {
    uint32_t magic;
    telecommand_payload_t payload;
    uint16_t checksum;
};




// downlink
struct __attribute__((packed)) telemetry_payload_t {
    uint32_t ut;
    uint8_t phase;
    float battery_voltage;

    // gps data
    int32_t lat_nmea, lon_nmea;
    uint8_t satellites;

    // navigation
    float roll, pitch, yaw;

    float altitude;
};

struct __attribute__((packed)) telemetry_packet_t {
    uint32_t magic;
    telemetry_payload_t payload;
    uint16_t checksum;
};




// config
enum TeleconfigID : uint8_t {
    ACK = 1,
    NACK,
    SET_W
};

struct __attribute__((packed)) teleconfig_payload_t {
    uint8_t id;
    int32_t param;
};

struct __attribute__((packed)) teleconfig_packet_t {
    uint32_t magic;
    teleconfig_payload_t payload;
    uint16_t checksum;
};