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

#include "physics_engine.h"
#include "pid_controller.h"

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



// Mapping from Flap Degree (Index 0-45) to Servo Rotation Degree
const double CAM_SERVO_TABLE[46] = {
    0.00, 0.47, 0.94, 1.41, 1.88, 2.35, 2.83, 3.29, 3.77, 4.25,
    4.73, 5.21, 5.69, 6.17, 6.65, 7.13, 7.61, 8.10, 8.58, 9.06,
    9.54, 10.02, 10.50, 10.98, 11.46, 11.94, 12.41, 12.89, 13.36, 13.83,
    14.30, 14.77, 15.24, 15.70, 16.16, 16.62, 17.08, 17.53, 17.98, 18.43,
    18.88, 19.32, 19.75, 20.19, 20.62, 21.04
};

// Forward Mapping: Flap -> Servo
double get_servo_angle_from_cam(double flap_angle) {
    flap_angle = std::max(0.0, std::min(45.0, flap_angle));
    int i = static_cast<int>(flap_angle);
    if (i >= 45) return CAM_SERVO_TABLE[45];

    double weight = flap_angle - i;
    return CAM_SERVO_TABLE[i] * (1.0 - weight) + CAM_SERVO_TABLE[i+1] * weight;
}

// Inverse Mapping: Servo -> Flap (Linear interpolation search)
double get_flap_angle_from_servo(double servo_angle) {
    servo_angle = std::max(0.0, std::min(21.04, servo_angle));
    for (int i = 0; i < 45; ++i) {
        if (servo_angle >= CAM_SERVO_TABLE[i] && servo_angle <= CAM_SERVO_TABLE[i+1]) {
            double range = CAM_SERVO_TABLE[i+1] - CAM_SERVO_TABLE[i];
            double weight = (servo_angle - CAM_SERVO_TABLE[i]) / range;
            return static_cast<double>(i) + weight;
        }
    }
    return 45.0;
}

int main() {
    std::srand(std::time(0));

    // --- Initial Conditions (Burnout State) ---
    double altitude = BURNOUT_ALTITUDE;
    double velocity = BURNOUT_VELOCITY;
    double target_apogee = TARGET_APOGEE;
    double dt = 0.05; // 20Hz Loop

    PIDState airbrake_pid;

    // Physical State of Hardware
    double actual_servo_angle = 0.0;
    double actual_flap_angle = 0.0;

    // Deployment Ramp Variables
    double RAMP_DURATION = 0.0; // Time to ramp from 0 to full control effort

    // --- 1. Open CSV ---
    std::ofstream log_file("sitl_flight_log.csv");
    if (!log_file.is_open()) {
        std::cerr << "Error: Could not open sitl_flight_log.csv for writing!\n";
        return 1;
    }

    log_file << "Time(s),Alt(m),Vel(m/s),Unbraked_Pred(m),PID_Wants(deg),Actual_Flap(deg),Actual_Servo(deg)\n";

    log_file << std::fixed << std::setprecision(3);
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "Starting SITL simulation (Servo-Limited Logic)...\n";

    using Clock = std::chrono::steady_clock;
    auto simulation_start = Clock::now();
    auto next_tick = simulation_start;

    // --- 2. Simulation Loop ---
    for (double t = 0; t < 20.0; t += dt) {

        // Ramp factor for gradual deployment (prevents shock to the system at t=0)
        double ramp_factor = RAMP_DURATION > 0.0 ? std::min(1.0, t / RAMP_DURATION) : 1.0;
        double max_control_effort = 45.0 * ramp_factor; // Linearly ramp from 0 to 45 degrees over RAMP_DURATION seconds
        // A. Prediction (What we think will happen if we do nothing)
        double unbraked_pred = predict_apogee(0.0, altitude, velocity);

        // B. Controller Logic (Decision)
        double desired_flap_angle = calculate_control_effort(altitude, velocity, target_apogee, dt, airbrake_pid);
        // Apply ramp factor to prevent sudden large control efforts at the start of the simulation
        desired_flap_angle = std::max(0.0, std::min(max_control_effort, desired_flap_angle));

        // C. Hardware Mapping (Decision -> Motor Command)
        double desired_servo_angle = get_servo_angle_from_cam(desired_flap_angle);

        // D. Hardware Actuation (Slew Rate Limit applied to the MOTOR)
        // Servo speed is roughly 285 deg/s
        actual_servo_angle = slew_rate_limiter(desired_servo_angle, actual_servo_angle, dt);

        // E. Mechanical Feedback (Motor Pos -> Flap Pos)
        actual_flap_angle = get_flap_angle_from_servo(actual_servo_angle);

        // Log state BEFORE physics integration
        log_file << t << ","
                 << altitude << ","
                 << velocity << ","
                 << unbraked_pred << ","
                 << desired_flap_angle << ","
                 << actual_flap_angle << ","
                 << actual_servo_angle << "\n";

        if (std::fmod(t, 0.5) < dt) {
            std::cout << "T: " << t << "s | Alt: " << altitude << "m | Pred: " << unbraked_pred
                      << "m | Flap: " << actual_flap_angle << " deg\n";
        }

        if (velocity <= 0) break; // Apogee reached

        // F. Physics Integration
        double drag_force = calculate_drag(actual_flap_angle, altitude, velocity);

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

    double unbraked_apogee = predict_apogee(0.0, BURNOUT_ALTITUDE, BURNOUT_VELOCITY);
    double airbrake_reduction = unbraked_apogee - altitude;
    double airbrake_reduction_ft = airbrake_reduction * 3.28084;
    std::cout << "Airbrake Reduction Achieved: " << airbrake_reduction << " m (" << airbrake_reduction_ft << " ft)\n";
    std::cout << "Real elapsed time: " << real_elapsed << " s\n";

    // --- 3. Run Plot Script ---
    std::cout << "Running plot_log.py...\n";
    system("python3 plot_log.py");

    return 0;
}
