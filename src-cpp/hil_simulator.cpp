/**
 * @file hil_simulator.cpp
 * @brief Standalone real-time HIL plant/controller simulation at 20 Hz.
 *
 * This executable runs both the PDR plant and controller on the host. It is a
 * convenient demonstration and diagnostic tool; the serial HIL executable is
 * used when the controller runs on the Teensy 4.1.
 */

#include <iostream>
#include <fstream>
#include <cmath>
#include <vector>
#include <iomanip>
#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <chrono>
#include <thread>

#include "pdr_controller.h"
#include "pdr_physics_engine.h"

// TARGET APOGEE (in meters) - This was the target discussed in the latest report, based on the best case from OpenRocket simulations.
// const double TARGET_APOGEE = 1341.12; // 4400 ft in meters

// MINI MOTOR TEST APOGEE
const double TARGET_APOGEE = 220.0; // 720 ft in meters

// TAKEN FROM LATEST OPENROCKET SIMULATION BEST CASE (2026-01-30)
// const double BURNOUT_ALTITUDE = 260.033;
// const double BURNOUT_VELOCITY = 180.149;

// MINI MOTOR TEST CONDITIONS
const double BURNOUT_ALTITUDE = 141.048; // Altitude at motor burnout in meters
const double BURNOUT_VELOCITY = 49.419; // Velocity at motor burnout in m/s



int main() {
    std::srand(std::time(0));

    // --- Initial Conditions (Burnout State) ---
    double altitude = BURNOUT_ALTITUDE;
    double velocity = BURNOUT_VELOCITY;
    double target_apogee = TARGET_APOGEE;
    double dt = 0.05; // 20Hz Loop

    PDRControllerState airbrake_controller;

    double actual_deployment_percent = 0.0;

    // Deployment Ramp Variables
    double RAMP_DURATION = 0.0; // Time to ramp from 0 to full control effort

    // --- 1. Open CSV ---
    std::ofstream log_file("hil_flight_log.csv");
    if (!log_file.is_open()) {
        std::cerr << "Error: Could not open hil_flight_log.csv for writing!\n";
        return 1;
    }

    log_file << "Time(s),Alt(m),Vel(m/s),Unbraked_Pred(m),"
             << "Controller_Command(%),Actual_Deployment(%),Exposed_Area(cm2)\n";

    log_file << std::fixed << std::setprecision(3);
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "Starting 20 Hz PDR area-percentage HIL simulation...\n";

    using Clock = std::chrono::steady_clock;
    auto simulation_start = Clock::now();
    auto next_tick = simulation_start;

    // --- 2. Simulation Loop ---
    for (double t = 0; t < 20.0; t += dt) {

        // Ramp factor for gradual deployment (prevents shock to the system at t=0)
        double ramp_factor = RAMP_DURATION > 0.0 ? std::min(1.0, t / RAMP_DURATION) : 1.0;
        double max_control_effort = 100.0 * ramp_factor;
        // A. Prediction (What we think will happen if we do nothing)
        double unbraked_pred =
            predict_apogee_from_deployment(0.0, altitude, velocity);

        // B. Controller Logic (Decision)
        double desired_deployment_percent = calculate_deployment_percent(
            altitude,
            velocity,
            target_apogee,
            dt,
            airbrake_controller
        );
        // Apply ramp factor to prevent sudden large control efforts at the start of the simulation
        desired_deployment_percent = std::max(
            0.0,
            std::min(max_control_effort, desired_deployment_percent)
        );

        // C. Preliminary actuator response in the percentage domain.
        actual_deployment_percent = deployment_rate_limiter(
            desired_deployment_percent,
            actual_deployment_percent,
            dt
        );
        const double exposed_area_cm2 =
            exposed_area_from_percent(actual_deployment_percent) * 1.0e4;

        // Log state BEFORE physics integration
        log_file << t << ","
                 << altitude << ","
                 << velocity << ","
                 << unbraked_pred << ","
                 << desired_deployment_percent << ","
                 << actual_deployment_percent << ","
                 << exposed_area_cm2 << "\n";

        if (std::fmod(t, 0.5) < dt) {
            std::cout << "T: " << t << "s | Alt: " << altitude << "m | Pred: " << unbraked_pred
                      << "m | Deployment: " << actual_deployment_percent
                      << "%\n";
        }

        if (velocity <= 0) break; // Apogee reached

        // F. Physics Integration
        double drag_force = calculate_drag_from_deployment(
            actual_deployment_percent,
            altitude,
            velocity
        );

        //Noise Stress Test to simulate real-world variability (e.g., wind gusts, sensor noise)
        double noise_intensity = 0.5; // Set to 0 for no noise, increase for more variability
        double noise_factor = 1.0 + ((static_cast<double>(std::rand()) / RAND_MAX) * (noise_intensity * 2.0) - noise_intensity);
        drag_force *= noise_factor;

        // Introduce bias to test robustness (e.g., miscalibrated drag coefficient). Default is 1.0 (no bias).
        drag_force *= 1.00;

        // Update physics
        double acceleration = -GRAVITY - (drag_force / VEHICLE_MASS);
        velocity += acceleration * dt;
        altitude += velocity * dt;

        next_tick += std::chrono::milliseconds(50);
        std::this_thread::sleep_until(next_tick);
    }

    auto simulation_end = Clock::now();
    double real_elapsed = std::chrono::duration<double>(simulation_end - simulation_start).count();

    log_file.close();

    double error = (altitude - target_apogee);
    double altitude_ft = altitude * 3.28084;
    double target_apogee_ft = target_apogee * 3.28084;
    double error_ft = error * 3.28084;

    std::cout << "\n--- FINAL APOGEE: " << altitude << " m (" << altitude_ft << " ft) ---\n";
    std::cout << "Target: " << target_apogee << " m (" << target_apogee_ft << " ft) | Error: " << error << " m (" << error_ft << " ft)\n";
    std::cout << "Percentage Error: " << (error / target_apogee) * 100 << " %\n";

    double unbraked_apogee = predict_apogee_from_deployment(
        0.0,
        BURNOUT_ALTITUDE,
        BURNOUT_VELOCITY
    );
    double airbrake_reduction = unbraked_apogee - altitude;
    double airbrake_reduction_ft = airbrake_reduction * 3.28084;
    std::cout << "Airbrake Reduction Achieved: " << airbrake_reduction << " m (" << airbrake_reduction_ft << " ft)\n";
    std::cout << "Real elapsed time: " << real_elapsed << " s\n";

    // --- 3. Run Plot Script ---
    return 0;
}
