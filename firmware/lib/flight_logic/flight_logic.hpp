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


class FlightLogic {
private:
    FlightPhase phase;

    float last_ut;
    bool armed;
public:
    // ctor
    FlightLogic();

    // attribs
    float ut;
    float input_cmd[3];  // roll, pitch, throttle
    float output_cmd[3]; // roll, pitch, throttle

    // methods
    void update();

    // setters
    inline void arm()    { this->armed = true; }
    inline void disarm() { this->armed = false; }

    // getters
    inline bool is_armed() const { return this->armed; }
    inline FlightPhase get_phase() const { return this->phase; }
};