/**
 * @file pdr_physics_engine.cpp
 * @brief Host implementation of the PDR exposed-area airbrake model.
 *
 * The closed-body baseline is temporarily inherited from the previous SITL.
 * Incremental airbrake drag uses the PDR values of 130.6 cm2 and Cd = 1.28.
 */

#include "pdr_physics_engine.h"

#include <algorithm>
#include <cmath>

const double GRAVITY = 9.80665;
// Transitional mini-motor baseline retained for Phase A. Phase D replaces
// this mass and the closed-vehicle drag curve with the 2026-2027 full flight.
const double VEHICLE_MASS = 22.807;
const double PREDICTION_FREQUENCY = 50.0;
const double PDR_MAX_EXPOSED_AREA_M2 = 0.01306;
const double PDR_FLAT_PLATE_CD = 1.28;

namespace {

constexpr double GROUND_TEMPERATURE_C = 15.0;
constexpr double GROUND_PRESSURE_PA = 101325.0;
constexpr double R_AIR = 287.058;
constexpr double LAPSE_RATE = 0.0065;
constexpr double BASE_REFERENCE_AREA_M2 = 0.02150;

// Closed-vehicle values inherited from the previous SITL. Airbrake drag below
// is exclusively the new PDR exposed-area model.
constexpr double BASE_MACH_AXIS[4] = {0.0, 0.18, 0.36, 0.54};
constexpr double BASE_CD_AXIS[4] = {0.0, 0.329, 0.311, 0.319};

double interpolate_base_cd(double mach) {
    const double limited_mach = std::max(0.0, std::min(0.54, mach));

    int lower_index = 0;
    while (lower_index < 2 &&
           limited_mach > BASE_MACH_AXIS[lower_index + 1]) {
        ++lower_index;
    }

    const double span =
        BASE_MACH_AXIS[lower_index + 1] - BASE_MACH_AXIS[lower_index];
    const double weight =
        (limited_mach - BASE_MACH_AXIS[lower_index]) / span;

    return BASE_CD_AXIS[lower_index] * (1.0 - weight) +
           BASE_CD_AXIS[lower_index + 1] * weight;
}

double atmosphere_temperature_k(double altitude_m) {
    return (GROUND_TEMPERATURE_C + 273.15) -
           LAPSE_RATE * altitude_m;
}

double atmosphere_pressure_pa(double altitude_m) {
    const double temperature_k = atmosphere_temperature_k(altitude_m);
    const double ground_temperature_k = GROUND_TEMPERATURE_C + 273.15;

    return GROUND_PRESSURE_PA * std::pow(
        temperature_k / ground_temperature_k,
        GRAVITY / (R_AIR * LAPSE_RATE)
    );
}

}  // namespace

double clamp_deployment_percent(double deployment_percent) {
    return std::max(0.0, std::min(100.0, deployment_percent));
}

double exposed_area_from_percent(double deployment_percent) {
    return PDR_MAX_EXPOSED_AREA_M2 *
           clamp_deployment_percent(deployment_percent) / 100.0;
}

double calculate_drag_from_deployment(
    double deployment_percent,
    double altitude,
    double velocity
) {
    const double temperature_k = atmosphere_temperature_k(altitude);
    const double air_density =
        atmosphere_pressure_pa(altitude) / (R_AIR * temperature_k);
    const double speed_of_sound =
        std::sqrt(1.4 * R_AIR * temperature_k);
    const double mach_number = std::abs(velocity) / speed_of_sound;

    const double closed_vehicle_cd_area =
        interpolate_base_cd(mach_number) * BASE_REFERENCE_AREA_M2;
    const double airbrake_cd_area =
        PDR_FLAT_PLATE_CD * exposed_area_from_percent(deployment_percent);
    const double total_cd_area =
        closed_vehicle_cd_area + airbrake_cd_area;

    return 0.5 * air_density * std::pow(velocity, 2.0) * total_cd_area;
}

double predict_apogee_from_deployment(
    double deployment_percent,
    double altitude,
    double velocity
) {
    const double dt = 1.0 / PREDICTION_FREQUENCY;
    const double rk4_weight = 1.0 / 6.0;
    double apogee_prediction = altitude;
    double current_velocity = velocity;

    const auto calculate_acceleration =
        [deployment_percent](double current_altitude, double velocity_value) {
            return -GRAVITY -
                   calculate_drag_from_deployment(
                       deployment_percent,
                       current_altitude,
                       velocity_value
                   ) / VEHICLE_MASS;
        };

    while (current_velocity > 0.0) {
        const double position_k1 = current_velocity;
        const double velocity_k1 =
            calculate_acceleration(apogee_prediction, current_velocity);

        const double position_k2 =
            current_velocity + 0.5 * velocity_k1 * dt;
        const double velocity_k2 = calculate_acceleration(
            apogee_prediction + 0.5 * position_k1 * dt,
            current_velocity + 0.5 * velocity_k1 * dt
        );

        const double position_k3 =
            current_velocity + 0.5 * velocity_k2 * dt;
        const double velocity_k3 = calculate_acceleration(
            apogee_prediction + 0.5 * position_k2 * dt,
            current_velocity + 0.5 * velocity_k2 * dt
        );

        const double position_k4 = current_velocity + velocity_k3 * dt;
        const double velocity_k4 = calculate_acceleration(
            apogee_prediction + position_k3 * dt,
            current_velocity + velocity_k3 * dt
        );

        apogee_prediction += rk4_weight *
            (position_k1 + 2.0 * position_k2 +
             2.0 * position_k3 + position_k4) * dt;

        current_velocity += rk4_weight *
            (velocity_k1 + 2.0 * velocity_k2 +
             2.0 * velocity_k3 + velocity_k4) * dt;
    }

    return apogee_prediction;
}
