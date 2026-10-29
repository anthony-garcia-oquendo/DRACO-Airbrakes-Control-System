#ifndef PDR_CONTROLLER_H
#define PDR_CONTROLLER_H

/**
 * @file pdr_controller.h
 * @brief Percentage-domain apogee controller for the PDR HIL model.
 */

/** Persistent state required by the PI/PID calculation between 20 Hz steps. */
struct PDRControllerState {
    /** Accumulated apogee error used by the integral term. */
    double integral = 0.0;

    /** Previous apogee error used by the derivative term. */
    double prev_error = 0.0;
};

/** Highest permitted exposed-area command. */
extern const double MAX_DEPLOYMENT_PERCENT;

/** Preliminary full-deployment time reported in the PDR, in seconds. */
extern const double PDR_FULL_DEPLOYMENT_TIME_S;

/** Maximum simulated deployment-rate magnitude, in percentage points/second. */
extern const double MAX_DEPLOYMENT_RATE_PERCENT_PER_SEC;

/**
 * @brief Calculate the desired airbrake exposed-area percentage.
 *
 * The controller predicts the unbraked apogee, compares it with the target,
 * applies the preliminary gains, and clamps the result to 0-100%.
 *
 * @param current_altitude Current altitude in meters.
 * @param current_velocity Current vertical velocity in meters per second.
 * @param target_apogee Desired apogee in meters.
 * @param dt Controller timestep in seconds.
 * @param state Persistent controller state updated by this call.
 * @return Desired exposed-area percentage between 0.0 and 100.0.
 */
double calculate_deployment_percent(
    double current_altitude,
    double current_velocity,
    double target_apogee,
    double dt,
    PDRControllerState& state
);

/**
 * @brief Limit deployment motion to the preliminary actuator response rate.
 * @param target_percent Desired exposed-area percentage.
 * @param current_percent Current simulated exposed-area percentage.
 * @param dt Simulation timestep in seconds.
 * @return Rate-limited percentage between 0.0 and 100.0.
 */
double deployment_rate_limiter(
    double target_percent,
    double current_percent,
    double dt
);

#endif
