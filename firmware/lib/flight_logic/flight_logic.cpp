#include "flight_logic.hpp"
#include "libgnc/math/vector.hpp"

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

void FlightLogic::initialize_attitude_filter() {
    EKF::StateMatrix P0 = EKF::StateMatrix::Zero();

    // quaternion uncertainty
    for (int i=0; i<4; ++i)
        P0(i, i) = 0.1f;

    // gyroscope bias uncertainty
    for (int i=4; i<7; ++i)
        P0(i, i) = 0.01f;

    const gnc::Quat<float> q0 {
        1.0f, 0.0f, 0.0f, 0.0f
    };

    attitude_ekf.initialize(q0, P0);

    // numerical Jacobian
    attitude_ekf.set_jacobian_epsilon(1e-4f);

    // R accelerometer
    R_accel(0, 0) = 0.03f;
    R_accel(1, 1) = 0.03f;
    R_accel(2, 2) = 0.03f;

    state.orientation = q0;
    state.angular_velocity = {0.0f, 0.0f, 0.0f};
}

void FlightLogic::update_attitude(const float dt) {
    if (!std::isfinite(dt) || dt <= 0.0f || dt > 0.1f) return;

    // sensor measurements
    const gnc::Vec3f gyro = this->measurement.angular_velocity; // rad/s
    const gnc::Vec3f accel = this->measurement.acceleration - this->accel_bias; // g

    // process noise
    EKF::StateMatrix Q = EKF::StateMatrix::Zero();

    for (int i=0; i<4; ++i)
        Q(i, i) = 1e-5f * dt;

    for (int i=4; i<7; ++i)
        Q(i, i) = 1e-8f * dt;

    this->attitude_ekf.set_process_noise(Q);

    // prediction
    this->attitude_ekf.predict(gyro, dt);

    // accelerometer correction
    const float accel_norm = gnc::norm(accel);

    // accept acceleration measurements close to 1g.
    if (accel_norm > 0.85f && accel_norm < 1.15f) {
        this->attitude_ekf.update_accelerometer(accel, gravity_reference, R_accel);
    }

    // update flight state
    this->state.orientation = gnc::normalized(this->attitude_ekf.get_orientation());
    this->state.angular_velocity = gyro - this->attitude_ekf.get_gyro_bias();
}

// CTOR
<<<<<<< Updated upstream
FlightLogic::FlightLogic() : phase(FlightPhase::PRE_FLIGHT), armed(false), output_cmd(0.0f, 0.0f, 0.0f)  {}

void FlightLogic::update() {
    static float pressure_0 = 1010.0f;
    static uint32_t last_ut = 0;
    float dt = static_cast<float>(this->measurement.ut - last_ut) / 1000.0f;
    last_ut = this->measurement.ut;

    // update altitude (QFE)
    this->altitude_baro = 44330.f*(1.f - powf(this->measurement.pressure/pressure_0, .1903f));
=======
FlightLogic::FlightLogic() : phase(FlightPhase::PRE_FLIGHT), state{}, pressure_0(1010.0f), last_ut(0), armed(false), attitude_ekf{}, measurement{}, input_cmd{}, output_cmd(0.0f, 0.0f, 0.0f), altitude_baro(0.0f) {
    this->initialize_attitude_filter();
    this->accel_bias = gnc::Vec3f{0.0f, 0.0f, 0.0f};
}

void FlightLogic::update() {
    const float dt = static_cast<float>(this->measurement.ut - this->last_ut) / 1000.0f;
    this->last_ut = this->measurement.ut;

    // aux variables
    gnc::Vec3f gyro_bias;
    float raw_norm;

    // update altitude (QFE)
    this->altitude_baro = 44330.f*(1.f - powf(this->measurement.pressure/this->pressure_0, .1903f));

    // attitude estimation
    this->update_attitude(dt);
>>>>>>> Stashed changes

    // state machine
    switch (this->phase) {
        case FlightPhase::PRE_FLIGHT:
            // update initial pressure
<<<<<<< Updated upstream
            pressure_0 = (0.05f*this->measurement.pressure) + (0.95f*pressure_0);

            if (this->armed) this->phase = FlightPhase::FLIGHT; // ARM
=======
            pressure_0 = (0.8f*pressure_0) + (0.2f*this->measurement.pressure);

            // calibrate gyro
            gyro_bias = this->attitude_ekf.get_gyro_bias();
            gyro_bias = 0.8f*gyro_bias + 0.2f*this->measurement.angular_velocity;
            this->attitude_ekf.set_gyro_bias(gyro_bias);

            // calibrate accel
            raw_norm = std::sqrt(
                this->measurement.acceleration[0] * this->measurement.acceleration[0] +
                this->measurement.acceleration[1] * this->measurement.acceleration[1] +
                this->measurement.acceleration[2] * this->measurement.acceleration[2]
            );

            if (raw_norm > 0.8f && raw_norm < 1.2f) {
                const gnc::Vec3f err = this->measurement.acceleration - gravity_reference;

                this->accel_bias = (0.9f*this->accel_bias) + (0.1f*err);
            }

            if (this->armed) {
                EKF::StateMatrix P0 = EKF::StateMatrix::Zero();
                for (int i=0; i<4; ++i) P0(i, i) = 0.05f;
                for (int i=4; i<7; ++i) P0(i, i) = 0.001f;

                const gnc::Quat<float> q0{1.0f, 0.0f, 0.0f, 0.0f};
                this->attitude_ekf.initialize(q0, P0);

                this->phase = FlightPhase::FLIGHT; // ARM
            }
>>>>>>> Stashed changes
            break;

        case FlightPhase::FLIGHT:
            // fly-by-wire stabilisation
            // this->input_cmd[0] = (this->target_ang_vel[0] - this->measurement.angular_velocity[0])*0.02f;
            // this->input_cmd[1] = (this->target_ang_vel[1] - this->measurement.angular_velocity[1])*0.02f;

            this->input_cmd[0] = this->target_ang_vel[0]/180.0f;
            this->input_cmd[1] = this->target_ang_vel[1]/180.0f;

            // control actuators
            if (dt > 0.0f) {
<<<<<<< Updated upstream
                this->output_cmd[0] = clamp(damper(this->output_cmd[0], this->input_cmd[0], dt));
                this->output_cmd[1] = clamp(damper(this->output_cmd[1], this->input_cmd[1], dt));
                this->output_cmd[2] = clamp(damper(this->output_cmd[2], this->input_cmd[2], dt), 0.0f);
=======
                // roll
                this->output_cmd[0] = clamp(
                    actuator_filter(
                        this->output_cmd[0],
                        this->input_cmd[0],
                        dt
                    )
                );

                // pitch
                this->output_cmd[1] = clamp(
                    actuator_filter(
                        this->output_cmd[1],
                        this->input_cmd[1],
                        dt
                    )
                );

                // throttle
                this->output_cmd[2] = clamp(
                    actuator_filter(
                        this->output_cmd[2],
                        this->input_cmd[2],
                        dt,
                        100.0f,
                        0.5f
                    ),
                    0.0f, 1.0f
                );
>>>>>>> Stashed changes
            }

            if (!this->armed) this->phase = FlightPhase::SHUTDOWN; // DISARM
            break;

        case FlightPhase::SHUTDOWN:
            if (this->armed) { // ARM
                this->phase = FlightPhase::PRE_FLIGHT;
                this->armed = false;
<<<<<<< Updated upstream
=======
                this->attitude_ekf.set_gyro_bias({0.0f, 0.0f, 0.0f});
                this->accel_bias = {0.0f, 0.0f, 0.0f};
>>>>>>> Stashed changes
            }
            break;
    }

    if (!this->armed) {
        this->output_cmd[0] = 0.0f;
        this->output_cmd[1] = 0.0f;
        this->output_cmd[2] = 0.0f;
    }
}