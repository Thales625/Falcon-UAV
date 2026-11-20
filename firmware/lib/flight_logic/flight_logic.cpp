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

float clamp(float value, float min=-1.0f, float max=1.0f) {
    if (value > max) return max;
    if (value < min) return min;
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
FlightLogic::FlightLogic() : phase(FlightPhase::PRE_FLIGHT), last_ut(0.0f), armed(false), output_cmd(0.0f, 0.0f, 0.0f)  {}

void FlightLogic::update() {
    float dt = static_cast<float>(this->ut - this->last_ut) / 1000.0f;
    this->last_ut = this->ut;

    // state machine
    switch (this->phase) {
        case FlightPhase::PRE_FLIGHT:
            if (this->armed) this->phase = FlightPhase::FLIGHT; // ARM
            break;

        case FlightPhase::FLIGHT:
            // control actuators
            if (dt > 0.0f) {
                this->output_cmd[0] = clamp(damper(this->output_cmd[0], this->input_cmd[0], dt));
                this->output_cmd[1] = clamp(damper(this->output_cmd[1], this->input_cmd[1], dt));
                this->output_cmd[2] = clamp(damper(this->output_cmd[2], this->input_cmd[2], dt), 0.0f);
            }

            if (!this->armed) this->phase = FlightPhase::SHUTDOWN; // DISARM
            break;

        case FlightPhase::SHUTDOWN:
            if (this->armed) { // ARM
                this->phase = FlightPhase::PRE_FLIGHT;
                this->armed = false;
            }
            break;
    }

    if (!this->armed) {
        this->output_cmd[0] = 0.0f;
        this->output_cmd[1] = 0.0f;
        this->output_cmd[2] = 0.0f;
    }
}