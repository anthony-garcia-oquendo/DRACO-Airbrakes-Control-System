#include "pid_controller.h"

#include <algorithm>
#include <cmath>

#include "physics_engine.h"

// Mini-motor controller gains copied from src-cpp/pid_controller.cpp.
const double Kp = 1.5;
const double Ki = 0.04;
const double Kd = 0.0;

double calculate_control_effort(
    double current_alt,
    double current_vel,
    double target_apogee,
    double dt,
    PIDState& state
) {
    const double predicted = predict_apogee(0.0, current_alt, current_vel);
    const double error = predicted - target_apogee;

    const double proportional_output = Kp * error;

    state.integral += error * dt;
    state.integral = std::max(-50.0, std::min(50.0, state.integral));
    const double integral_output = Ki * state.integral;

    const double derivative = (error - state.prev_error) / dt;
    const double derivative_output = Kd * derivative;

    state.prev_error = error;

    double output_angle =
        proportional_output + integral_output + derivative_output;

    if (output_angle < 0.0) {
        output_angle = 0.0;
    }
    if (output_angle > 45.0) {
        output_angle = 45.0;
    }

    return output_angle;
}

double slew_rate_limiter(
    double target_angle,
    double current_angle,
    double dt
) {
    const double max_change = MAX_FLAP_SPEED_DEG_PER_SEC * dt;
    const double difference = target_angle - current_angle;
    const double change =
        std::max(-max_change, std::min(max_change, difference));
    const double new_angle = current_angle + change;

    return std::max(0.0, std::min(45.0, new_angle));
}
