#include <cmath>
#include <iostream>
#include <string>

#include "physics_engine.h"
#include "pid_controller.h"

namespace {

int failures = 0;

void check(bool condition, const std::string& description) {
    if (condition) {
        std::cout << "[PASS] " << description << '\n';
        return;
    }

    std::cerr << "[FAIL] " << description << '\n';
    ++failures;
}

bool approximately_equal(double left, double right, double tolerance) {
    return std::abs(left - right) <= tolerance;
}

}  // namespace

int main() {
    const double altitude_m = 141.048;
    const double velocity_mps = 49.419;

    check(
        approximately_equal(calculate_drag(0.0, altitude_m, 0.0), 0.0, 1e-12),
        "zero velocity produces zero drag"
    );

    const double drag_closed = calculate_drag(0.0, altitude_m, velocity_mps);
    const double drag_open = calculate_drag(45.0, altitude_m, velocity_mps);
    check(std::isfinite(drag_closed) && drag_closed > 0.0,
          "closed-flap drag is finite and positive");
    check(std::isfinite(drag_open) && drag_open > drag_closed,
          "fully deployed flaps produce more drag at the reference state");
    check(
        approximately_equal(
            calculate_drag(30.0, altitude_m, velocity_mps),
            calculate_drag(30.0, altitude_m, -velocity_mps),
            1e-9
        ),
        "drag magnitude is symmetric for positive and negative velocity"
    );
    check(
        calculate_drag(15.0, 1500.0, velocity_mps) <
            calculate_drag(15.0, 0.0, velocity_mps),
        "drag decreases as air density falls with altitude"
    );

    check(
        approximately_equal(predict_apogee(0.0, altitude_m, 0.0), altitude_m, 1e-12),
        "zero upward velocity predicts the current altitude as apogee"
    );

    const double apogee_closed = predict_apogee(0.0, altitude_m, velocity_mps);
    const double apogee_open = predict_apogee(45.0, altitude_m, velocity_mps);
    check(std::isfinite(apogee_closed) && apogee_closed > altitude_m,
          "positive upward velocity predicts a higher apogee");
    check(std::isfinite(apogee_open) && apogee_open < apogee_closed,
          "deployed flaps reduce predicted apogee");

    PIDState no_deployment_state{};
    const double no_deployment = calculate_control_effort(
        0.0,
        0.0,
        220.0,
        0.05,
        no_deployment_state
    );
    check(approximately_equal(no_deployment, 0.0, 1e-12),
          "controller closes flaps when predicted apogee is below target");

    PIDState full_deployment_state{};
    const double full_deployment = calculate_control_effort(
        altitude_m,
        velocity_mps,
        220.0,
        0.05,
        full_deployment_state
    );
    check(approximately_equal(full_deployment, 45.0, 1e-12),
          "controller clamps a large command to 45 degrees");

    PIDState integral_state{};
    for (int iteration = 0; iteration < 1000; ++iteration) {
        calculate_control_effort(
            altitude_m,
            velocity_mps,
            0.0,
            0.05,
            integral_state
        );
    }
    check(integral_state.integral <= 50.0 && integral_state.integral >= -50.0,
          "PID integral remains inside anti-windup limits");

    const double maximum_step = MAX_FLAP_SPEED_DEG_PER_SEC * 0.05;
    const double limited_opening = slew_rate_limiter(45.0, 0.0, 0.05);
    check(approximately_equal(limited_opening, maximum_step, 1e-9),
          "slew-rate limiter restricts opening speed");

    const double limited_closing = slew_rate_limiter(0.0, 45.0, 0.05);
    check(approximately_equal(limited_closing, 45.0 - maximum_step, 1e-9),
          "slew-rate limiter restricts closing speed");
    check(approximately_equal(slew_rate_limiter(-20.0, 0.0, 0.05), 0.0, 1e-12),
          "slew-rate limiter enforces the lower physical limit");
    check(approximately_equal(slew_rate_limiter(90.0, 45.0, 0.05), 45.0, 1e-12),
          "slew-rate limiter enforces the upper physical limit");

    if (failures != 0) {
        std::cerr << failures << " software unit test(s) failed\n";
        return 1;
    }

    std::cout << "All software unit tests passed\n";
    return 0;
}
