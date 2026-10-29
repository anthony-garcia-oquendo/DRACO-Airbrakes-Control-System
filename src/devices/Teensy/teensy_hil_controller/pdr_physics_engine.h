#ifndef TEENSY_PDR_PHYSICS_ENGINE_H
#define TEENSY_PDR_PHYSICS_ENGINE_H

/**
 * @file pdr_physics_engine.h
 * @brief Teensy copy of the 2026-2027 PDR exposed-area physics interface.
 *
 * This file intentionally mirrors the host implementation so the mock and
 * hardware HIL controllers execute the same equations.
 */

/** Standard gravitational acceleration in meters per second squared. */
extern const double GRAVITY;

/** Transitional mini-motor vehicle mass in kilograms. */
extern const double VEHICLE_MASS;

/** RK4 apogee-prediction integration frequency in hertz. */
extern const double PREDICTION_FREQUENCY;

/** Maximum combined exposed airbrake area from the PDR, in square meters. */
extern const double PDR_MAX_EXPOSED_AREA_M2;

/** Preliminary PDR flat-plate drag coefficient. */
extern const double PDR_FLAT_PLATE_CD;

/**
 * @brief Clamp a requested deployment to the valid 0-100% range.
 * @param deployment_percent Requested exposed-area percentage.
 * @return A safe percentage between 0.0 and 100.0.
 */
double clamp_deployment_percent(double deployment_percent);

/**
 * @brief Convert deployment percentage into exposed airbrake area.
 * @param deployment_percent Requested exposed-area percentage.
 * @return Combined exposed area of all surfaces, in square meters.
 */
double exposed_area_from_percent(double deployment_percent);

/**
 * @brief Calculate total closed-vehicle plus incremental airbrake drag.
 * @param deployment_percent Exposed-area command from 0 to 100%.
 * @param altitude Vehicle altitude in meters.
 * @param velocity Vertical velocity in meters per second.
 * @return Drag-force magnitude in newtons.
 */
double calculate_drag_from_deployment(
    double deployment_percent,
    double altitude,
    double velocity
);

/**
 * @brief Predict apogee with a fixed deployment using RK4 integration.
 * @param deployment_percent Fixed exposed-area percentage during prediction.
 * @param altitude Current altitude in meters.
 * @param velocity Current vertical velocity in meters per second.
 * @return Predicted apogee in meters.
 */
double predict_apogee_from_deployment(
    double deployment_percent,
    double altitude,
    double velocity
);

#endif
