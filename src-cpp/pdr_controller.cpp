/**
 * @file pdr_controller.cpp
 * @brief Host implementation of the 0-100% apogee controller.
 *
 * The gains are preliminary and intentionally isolated from the inherited
 * angle-domain controller so the original SITL remains reproducible.
 */

#include "pdr_controller.h"

#include <algorithm>

#include "pdr_physics_engine.h"

const double MAX_DEPLOYMENT_PERCENT = 100.0;
const double PDR_FULL_DEPLOYMENT_TIME_S = 0.164;
const double MAX_DEPLOYMENT_RATE_PERCENT_PER_SEC =
    MAX_DEPLOYMENT_PERCENT / PDR_FULL_DEPLOYMENT_TIME_S;

namespace {

// Preliminary percentage-domain gains. These must be retuned after the
// 2026-2027 vehicle model and measured actuator response are integrated.
constexpr double KP_PERCENT_PER_METER = 1.5;
constexpr double KI_PERCENT_PER_METER_SECOND = 0.04;
constexpr double KD_PERCENT_SECOND_PER_METER = 0.0;
constexpr double INTEGRAL_LIMIT = 50.0;

}  // namespace

double calculate_deployment_percent(
    double current_altitude,
    double current_velocity,
    double target_apogee,
    double dt,
    PDRControllerState& state
) {
    const double predicted_apogee = predict_apogee_from_deployment(
        0.0,
        current_altitude,
        current_velocity
    );
    const double error = predicted_apogee - target_apogee;

    const double proportional_output = KP_PERCENT_PER_METER * error;

    if (dt > 0.0) {
        state.integral += error * dt;
    }
    state.integral = std::max(
        -INTEGRAL_LIMIT,
        std::min(INTEGRAL_LIMIT, state.integral)
    );
    const double integral_output =
        KI_PERCENT_PER_METER_SECOND * state.integral;

    const double derivative =
        dt > 0.0 ? (error - state.prev_error) / dt : 0.0;
    const double derivative_output =
        KD_PERCENT_SECOND_PER_METER * derivative;

    state.prev_error = error;

    const double output_percent =
        proportional_output + integral_output + derivative_output;
    return clamp_deployment_percent(output_percent);
}

double deployment_rate_limiter(
    double target_percent,
    double current_percent,
    double dt
) {
    const double safe_target = clamp_deployment_percent(target_percent);
    const double safe_current = clamp_deployment_percent(current_percent);
    const double max_change =
        MAX_DEPLOYMENT_RATE_PERCENT_PER_SEC * std::max(0.0, dt);
    const double difference = safe_target - safe_current;
    const double change =
        std::max(-max_change, std::min(max_change, difference));

    return clamp_deployment_percent(safe_current + change);
}
