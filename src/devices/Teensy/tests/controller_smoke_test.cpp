#include <cassert>
#include <cmath>
#include <iostream>

#include "physics_engine.h"
#include "pid_controller.h"

int main() {
    PIDState state{};

    const double predicted_apogee = predict_apogee(0.0, 141.048, 49.419);
    assert(std::isfinite(predicted_apogee));
    assert(predicted_apogee > 141.048);

    const double flap_command = calculate_control_effort(
        141.048,
        49.419,
        220.0,
        0.05,
        state
    );

    assert(std::isfinite(flap_command));
    assert(flap_command >= 0.0);
    assert(flap_command <= 45.0);

    std::cout << "predicted_apogee=" << predicted_apogee << '\n';
    std::cout << "flap_command=" << flap_command << '\n';

    return 0;
}
