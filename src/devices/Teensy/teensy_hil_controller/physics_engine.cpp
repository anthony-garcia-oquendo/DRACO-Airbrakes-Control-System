#include "physics_engine.h"

#include <algorithm>
#include <cmath>

// Environmental constants copied from src-cpp/physics_engine.cpp.
const double GROUND_TEMPERATURE_C = 15.0;
const double GROUND_PRESSURE_PA = 101325.0;
const double GRAVITY = 9.80665;
const double R_AIR = 287.058;
const double LAPSE_RATE = 0.0065;
const double VEHICLE_MASS = 22.807;
const double PREDICTION_FREQUENCY = 50.0;

const double CD_TABLE[7][4] = {
    {0.0, 0.329, 0.311, 0.319},
    {0.0, 0.337, 0.318, 0.425},
    {0.0, 0.394, 0.372, 0.395},
    {0.0, 0.477, 0.455, 0.491},
    {0.0, 0.559, 0.569, 0.599},
    {0.0, 0.535, 0.530, 0.572},
    {0.0, 0.565, 0.562, 0.625}
};

const double FLAP_AXIS[7] = {
    0.0, 7.5, 15.0, 22.5, 30.0, 37.5, 45.0
};

const double MACH_AXIS[4] = {
    0.0, 0.18, 0.36, 0.54
};

const double AREA_TABLE[46] = {
    0.02150, 0.02197, 0.02249, 0.02301, 0.02352,
    0.02403, 0.02455, 0.02506, 0.02557, 0.02608,
    0.02658, 0.02708, 0.02759, 0.02808, 0.02858,
    0.02908, 0.02957, 0.03006, 0.03055, 0.03103,
    0.03151, 0.03198, 0.03246, 0.03292, 0.03339,
    0.03385, 0.03430, 0.03475, 0.03521, 0.03565,
    0.03608, 0.03652, 0.03695, 0.03737, 0.03779,
    0.03820, 0.03861, 0.03901, 0.03941, 0.03980,
    0.04018, 0.04056, 0.04093, 0.04130, 0.04166,
    0.04201
};

namespace {

double get_interpolated_cd(double flap, double mach) {
    flap = std::max(0.0, std::min(45.0, flap));
    mach = std::max(0.0, std::min(0.54, mach));

    int flap_index = 0;
    while (flap_index < 5 && flap > FLAP_AXIS[flap_index + 1]) {
        ++flap_index;
    }

    int mach_index = 0;
    while (mach_index < 2 && mach > MACH_AXIS[mach_index + 1]) {
        ++mach_index;
    }

    const double flap_weight =
        (flap - FLAP_AXIS[flap_index]) /
        (FLAP_AXIS[flap_index + 1] - FLAP_AXIS[flap_index]);

    const double mach_weight =
        (mach - MACH_AXIS[mach_index]) /
        (MACH_AXIS[mach_index + 1] - MACH_AXIS[mach_index]);

    const double c00 = CD_TABLE[flap_index][mach_index];
    const double c10 = CD_TABLE[flap_index + 1][mach_index];
    const double c01 = CD_TABLE[flap_index][mach_index + 1];
    const double c11 = CD_TABLE[flap_index + 1][mach_index + 1];

    return c00 * (1.0 - flap_weight) * (1.0 - mach_weight) +
           c10 * flap_weight * (1.0 - mach_weight) +
           c01 * (1.0 - flap_weight) * mach_weight +
           c11 * flap_weight * mach_weight;
}

double get_interpolated_area(double flap) {
    flap = std::max(0.0, std::min(45.0, flap));
    const int index = static_cast<int>(flap);

    if (index >= 45) {
        return AREA_TABLE[45];
    }

    const double weight = flap - index;
    return AREA_TABLE[index] * (1.0 - weight) +
           AREA_TABLE[index + 1] * weight;
}

double atmosphere_temperature_k(double altitude_m) {
    return (GROUND_TEMPERATURE_C + 273.15) -
           (LAPSE_RATE * altitude_m);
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

double calculate_drag(
    double flap_angle,
    double altitude,
    double velocity
) {
    const double temperature_k = atmosphere_temperature_k(altitude);
    const double air_density =
        atmosphere_pressure_pa(altitude) / (R_AIR * temperature_k);
    const double speed_of_sound =
        std::sqrt(1.4 * R_AIR * temperature_k);
    const double mach_number = std::abs(velocity) / speed_of_sound;
    const double drag_coefficient =
        get_interpolated_cd(flap_angle, mach_number);
    const double reference_area = get_interpolated_area(flap_angle);

    return 0.5 * air_density * std::pow(velocity, 2.0) *
           reference_area * drag_coefficient;
}

double predict_apogee(
    double flap_angle,
    double altitude,
    double velocity
) {
    const double dt = 1.0 / PREDICTION_FREQUENCY;
    const double rk4_weight = 1.0 / 6.0;
    double apogee_prediction = altitude;
    double current_velocity = velocity;

    const auto calculate_acceleration =
        [flap_angle](double current_altitude, double velocity_value) {
            return -GRAVITY -
                   calculate_drag(
                       flap_angle,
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
