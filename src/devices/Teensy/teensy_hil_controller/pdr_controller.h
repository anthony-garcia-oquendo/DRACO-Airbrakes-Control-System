#ifndef TEENSY_PDR_CONTROLLER_H
#define TEENSY_PDR_CONTROLLER_H

struct PDRControllerState {
    double integral = 0.0;
    double prev_error = 0.0;
};

extern const double MAX_DEPLOYMENT_PERCENT;
extern const double PDR_FULL_DEPLOYMENT_TIME_S;
extern const double MAX_DEPLOYMENT_RATE_PERCENT_PER_SEC;

double calculate_deployment_percent(
    double current_altitude,
    double current_velocity,
    double target_apogee,
    double dt,
    PDRControllerState& state
);

double deployment_rate_limiter(
    double target_percent,
    double current_percent,
    double dt
);

#endif
