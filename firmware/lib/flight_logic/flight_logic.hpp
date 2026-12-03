#pragma once

#include "libgnc/math/vector.hpp"
#include "libgnc/math/quaternion.hpp"
#include "libgnc/navigation/kalman/ekf.hpp"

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

using EKF = gnc::navigation::AttitudeEKF<float>;
constexpr gnc::Vec3f gravity_reference { 0.0f, 0.0f, 1.0f };
static EKF::Matrix3 R_accel = EKF::Matrix3::Zero();

enum FlightPhase : uint8_t {
    PRE_FLIGHT,
    FLIGHT,
    SHUTDOWN
};

struct MeasurementData {
    uint32_t ut;
    float pressure;
    float temperature;

    gnc::Vec3f acceleration;
    gnc::Vec3f angular_velocity;

    int32_t lat_nmea, lon_nmea;
};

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

    float pressure_0;
    uint32_t last_ut;
    bool armed;

    gnc::Vec3f accel_bias;

    // attitude estimation
    EKF attitude_ekf;

    void initialize_attitude_filter();
    void update_attitude(float dt);
public:
    // ctor
    FlightLogic();

    // attribs
    MeasurementData measurement;
    float input_cmd[3];  // roll, pitch, throttle
    float output_cmd[3]; // roll, pitch, throttle
    float altitude_baro;

    // methods
    void update();

    // setters
    inline void arm()    { this->armed = true; }
    inline void disarm() { this->armed = false; }

    // getters
    inline bool is_armed() const { return this->armed; }
    inline FlightPhase get_phase() const { return this->phase; }

    // state getters
    inline const FlightState& get_state() const { return this->state; }
    inline EKF::Quaternion get_orientation() const { return this->state.orientation; }
};