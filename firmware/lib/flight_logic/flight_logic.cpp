#include "flight_logic.hpp"

#include <cmath>

#ifdef SIMULATION_BUILD
#include <stddef.h>
#include <stdio.h>
#include <stdarg.h>
static sim_log_callback_t sim_log_cb = NULL;
void flight_logic_set_sim_logger(sim_log_callback_t cb) {
    sim_log_cb = cb;
}
void sim_log_internal(const char *fmt, ...) {
    if (!sim_log_cb) return;

    char buffer[256];

    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    sim_log_cb(buffer);
}
#endif

float clamp(float value) {
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    return value;
}

float damper(float current, float target, float dt) {
    static constexpr float damping_factor = 0.05;
    static constexpr float max_cmd_per_second = 10.0;

    float alpha = dt / (damping_factor + dt);
    float filtered_step = current + alpha * (target - current);

    float max_displacement = max_cmd_per_second * dt;
    float actual_displacement = filtered_step - current;
    if (actual_displacement > max_displacement) actual_displacement = max_displacement;
    else if (actual_displacement < -max_displacement) actual_displacement = -max_displacement;

    return current + actual_displacement;
}

// CTOR
FlightLogic::FlightLogic() : phase(FlightPhase::STANDBY) {
    this->trigger_shutdown = false;

    this->armed = false;
}

void FlightLogic::update() {
    static float pressure_0 = 1010.0f;
    static uint32_t last_ut = 0;
    float dt = static_cast<float>(this->measurement.ut - last_ut) / 1000.0f;
    last_ut = this->measurement.ut;

    // update initial pressure
    if (this->phase < FlightPhase::PRE_FLIGHT) {
        pressure_0 = (0.05f*this->measurement.pressure) + (0.95f*pressure_0);
        // LOG("Pressure 0: %f", pressure_0);
    }

    // update altitude (QFE)
    this->altitude_baro = 44330.f*(1.f - powf(this->measurement.pressure/pressure_0, .1903f));

    // set phase to standby if not armed
    if (!this->armed) {
        this->phase = FlightPhase::STANDBY;
    }

    // state machine
    switch (this->phase) {
        case FlightPhase::STANDBY:
            break;

        case FlightPhase::PRE_FLIGHT:
            break;

        case FlightPhase::ASCENT:
            break;

        case FlightPhase::DESCENT:
            break;

        case FlightPhase::SHUTDOWN:
            this->trigger_shutdown = true;
            break;
    }

    // fly-by-wire stabilisation
    this->input_cmd[0] = (this->target_ang_vel[0] - this->measurement.angular_velocity[0])/180.0f;
    this->input_cmd[1] = (this->target_ang_vel[1] - this->measurement.angular_velocity[1])/180.0f;

    // control servo
    if (dt > 0.0f) {
        // QUESTION: CLAMP INPUT or RESULT?
        this->output_cmd[0] = clamp(damper(this->output_cmd[0], this->input_cmd[0], dt));
        this->output_cmd[1] = clamp(damper(this->output_cmd[1], this->input_cmd[1], dt));
        this->output_cmd[2] = clamp(damper(this->output_cmd[2], this->input_cmd[2], dt));

        // LOG("ut: %d | dt: %.3f | pitch cmd: %.2f | pitch out: %.2f", this->measurement.ut, dt, this->input_cmd[1], this->output_cmd[1]);
    }
}