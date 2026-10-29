#ifndef TEENSY_HIL_PID_CONTROLLER_H
#define TEENSY_HIL_PID_CONTROLLER_H

struct PIDState {
    double integral = 0.0;
    double prev_error = 0.0;
    double last_time = 0.0;
};

const double MAX_FLAP_SPEED_DEG_PER_SEC = 285.71;

double calculate_control_effort(
    double current_alt,
    double current_vel,
    double target_apogee,
    double dt,
    PIDState& state
);

double slew_rate_limiter(
    double target_angle,
    double current_angle,
    double dt
);

#endif
