/**
 * @file test_pdr_area_controller.cpp
 * @brief Unit tests for PDR area conversion, drag, apogee, and controller limits.
 */

#include <cmath>
#include <iostream>
#include <string>

#include "pdr_controller.h"
#include "pdr_physics_engine.h"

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
        approximately_equal(exposed_area_from_percent(0.0), 0.0, 1e-12),
        "0 percent exposes zero airbrake area"
    );
    check(
        approximately_equal(
            exposed_area_from_percent(25.0),
            0.003265,
            1e-12
        ),
        "25 percent exposes one quarter of the PDR area"
    );
    check(
        approximately_equal(
            exposed_area_from_percent(100.0),
            0.01306,
            1e-12
        ),
        "100 percent exposes 130.6 square centimeters"
    );
    check(
        approximately_equal(
            exposed_area_from_percent(-10.0),
            0.0,
            1e-12
        ) &&
        approximately_equal(
            exposed_area_from_percent(110.0),
            0.01306,
            1e-12
        ),
        "area conversion clamps commands to 0 through 100 percent"
    );

    check(
        approximately_equal(
            calculate_drag_from_deployment(
                0.0,
                altitude_m,
                0.0
            ),
            0.0,
            1e-12
        ),
        "zero velocity produces zero drag"
    );

    const double drag_closed = calculate_drag_from_deployment(
        0.0,
        altitude_m,
        velocity_mps
    );
    const double drag_half = calculate_drag_from_deployment(
        50.0,
        altitude_m,
        velocity_mps
    );
    const double drag_open = calculate_drag_from_deployment(
        100.0,
        altitude_m,
        velocity_mps
    );

    check(
        std::isfinite(drag_closed) && drag_closed > 0.0,
        "closed-vehicle drag remains finite and positive"
    );
    check(
        drag_closed < drag_half && drag_half < drag_open,
        "drag increases with exposed-area percentage"
    );
    check(
        approximately_equal(
            drag_half - drag_closed,
            0.5 * (drag_open - drag_closed),
            1e-9
        ),
        "PDR incremental drag scales linearly with exposed area"
    );
    check(
        approximately_equal(
            calculate_drag_from_deployment(
                50.0,
                altitude_m,
                velocity_mps
            ),
            calculate_drag_from_deployment(
                50.0,
                altitude_m,
                -velocity_mps
            ),
            1e-9
        ),
        "drag magnitude is symmetric for positive and negative velocity"
    );
    check(
        calculate_drag_from_deployment(50.0, 1500.0, velocity_mps) <
            calculate_drag_from_deployment(50.0, 0.0, velocity_mps),
        "drag decreases as air density falls with altitude"
    );

    check(
        approximately_equal(
            predict_apogee_from_deployment(0.0, altitude_m, 0.0),
            altitude_m,
            1e-12
        ),
        "zero upward velocity predicts the current altitude as apogee"
    );

    const double apogee_closed = predict_apogee_from_deployment(
        0.0,
        altitude_m,
        velocity_mps
    );
    const double apogee_open = predict_apogee_from_deployment(
        100.0,
        altitude_m,
        velocity_mps
    );
    check(
        std::isfinite(apogee_closed) && apogee_closed > altitude_m,
        "positive upward velocity predicts a higher apogee"
    );
    check(
        std::isfinite(apogee_open) && apogee_open < apogee_closed,
        "100 percent deployment reduces predicted apogee"
    );

    PDRControllerState no_deployment_state{};
    const double no_deployment = calculate_deployment_percent(
        0.0,
        0.0,
        220.0,
        0.05,
        no_deployment_state
    );
    check(
        approximately_equal(no_deployment, 0.0, 1e-12),
        "controller commands 0 percent below target apogee"
    );

    PDRControllerState full_deployment_state{};
    const double full_deployment = calculate_deployment_percent(
        altitude_m,
        velocity_mps,
        0.0,
        0.05,
        full_deployment_state
    );
    check(
        approximately_equal(full_deployment, 100.0, 1e-12),
        "controller clamps a large command to 100 percent"
    );

    PDRControllerState integral_state{};
    for (int iteration = 0; iteration < 1000; ++iteration) {
        calculate_deployment_percent(
            altitude_m,
            velocity_mps,
            0.0,
            0.05,
            integral_state
        );
    }
    check(
        integral_state.integral <= 50.0 &&
        integral_state.integral >= -50.0,
        "controller integral remains inside anti-windup limits"
    );

    const double maximum_step =
        MAX_DEPLOYMENT_RATE_PERCENT_PER_SEC * 0.05;
    const double limited_opening =
        deployment_rate_limiter(100.0, 0.0, 0.05);
    check(
        approximately_equal(limited_opening, maximum_step, 1e-9),
        "rate limiter applies the preliminary 0.164 second deployment time"
    );
    check(
        approximately_equal(
            deployment_rate_limiter(-20.0, 0.0, 0.05),
            0.0,
            1e-12
        ) &&
        approximately_equal(
            deployment_rate_limiter(120.0, 100.0, 0.05),
            100.0,
            1e-12
        ),
        "rate limiter enforces 0 through 100 percent limits"
    );

    if (failures != 0) {
        std::cerr << failures << " PDR model unit test(s) failed\n";
        return 1;
    }

    std::cout << "All PDR area-percentage unit tests passed\n";
    return 0;
}
