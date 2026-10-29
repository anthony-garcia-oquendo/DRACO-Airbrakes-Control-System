/**
 * @file controller_smoke_test.cpp
 * @brief Minimal native build check for the Teensy controller source copies.
 */

#include <cassert>
#include <cmath>
#include <iostream>

#include "pdr_controller.h"
#include "pdr_physics_engine.h"

int main() {
    PDRControllerState state{};

    const double predicted_apogee =
        predict_apogee_from_deployment(0.0, 141.048, 49.419);
    assert(std::isfinite(predicted_apogee));
    assert(predicted_apogee > 141.048);

    const double deployment_percent = calculate_deployment_percent(
        141.048,
        49.419,
        220.0,
        0.05,
        state
    );

    assert(std::isfinite(deployment_percent));
    assert(deployment_percent >= 0.0);
    assert(deployment_percent <= 100.0);

    std::cout << "predicted_apogee=" << predicted_apogee << '\n';
    std::cout << "deployment_percent=" << deployment_percent << '\n';

    return 0;
}
