#pragma once

#include "libgnc/math/vector.hpp"
#include "libgnc/math/quaternion.hpp"

#ifndef SIMULATION_BUILD
#include "esp_log.h"
#include <cstdint>
#define LOG(fmt, ...) ESP_LOGI("flight_logic", fmt, ##__VA_ARGS__)
#else
typedef void (*sim_log_callback_t)(const char *msg);
void flight_logic_set_sim_logger(sim_log_callback_t cb);
void sim_log_internal(const char *fmt, ...);
typedef unsigned int uint32_t;
typedef signed int int32_t;
typedef unsigned char uint8_t;
typedef signed char int8_t;
#ifndef CTYPESGEN
#define LOG(fmt, ...) sim_log_internal(fmt, ##__VA_ARGS__)
#endif
#endif

enum FlightPhase : uint8_t {
    PRE_FLIGHT,
    FLIGHT,
    SHUTDOWN
};

// Kalman filter input
struct MeasurementData {
    uint32_t ut;
    float pressure;
    float temperature;
    gnc::Vec3f acceleration;
    gnc::Vec3f angular_velocity;
    int32_t lat_nmea, lon_nmea;
};

// Kalman filter output
struct FlightState {
    gnc::Vec3f position;
    gnc::Vec3f velocity;

    gnc::Quat<float> orientation;
    gnc::Vec3f angular_velocity;
};

class FlightLogic {
private:
    FlightPhase phase;

    FlightState state;

    bool armed;
public:
    // ctor
    FlightLogic();

    // attribs
    MeasurementData measurement;
    float target_ang_vel[2]; // roll, pitch
    float input_cmd[3];      // roll, pitch, throttle
    float output_cmd[3];     // roll, pitch, throttle
    float altitude_baro;

    // methods
    void update();

    // setters
    inline void arm()    { this->armed = true; }
    inline void disarm() { this->armed = false; }

    // getters
    inline bool is_armed() const { return this->armed; }
    inline FlightPhase get_phase() const { return this->phase; }
};