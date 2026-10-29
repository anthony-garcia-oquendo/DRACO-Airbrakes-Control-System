/**
 * @file teensy_hil_controller.ino
 * @brief Teensy 4.1 firmware for DRACO protocol-version-2 controller HIL.
 *
 * The firmware receives simulated rocket state at 20 Hz, calculates a
 * 0-100% exposed-area command, and returns that command with computation time.
 * It does not yet drive a physical servo or read physical flight sensors.
 */

#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "pdr_controller.h"
#include "pdr_physics_engine.h"

namespace {

constexpr double TARGET_APOGEE_M = 220.0;
constexpr double CONTROLLER_DT_S = 0.05;
constexpr unsigned long STATE_TIMEOUT_MS = 250;
constexpr size_t RX_BUFFER_SIZE = 128;

PDRControllerState controller_state{};

char rx_buffer[RX_BUFFER_SIZE];
size_t rx_index = 0;

unsigned long last_state_ms = 0;
bool received_state = false;
bool timeout_reported = false;

/** Reset integral and previous-error memory to a safe initial state. */
void reset_controller() {
    controller_state = PDRControllerState{};
}

void send_error(const char* reason) {
    Serial.print("ERR,");
    Serial.println(reason);
}

void send_ready() {
    Serial.print("READY,TEENSY_HIL,2,");
    Serial.print(1.0 / CONTROLLER_DT_S, 0);
    Serial.print(",");
    Serial.println(TARGET_APOGEE_M, 3);
}

/** Parse one STATE packet, run the controller, and transmit a CMD response. */
void process_state_packet(char* packet) {
    unsigned long sequence = 0;
    double simulation_time = 0.0;
    double altitude = 0.0;
    double velocity = 0.0;
    double acceleration = 0.0;

    const int parsed = std::sscanf(
        packet,
        "STATE,%lu,%lf,%lf,%lf,%lf",
        &sequence,
        &simulation_time,
        &altitude,
        &velocity,
        &acceleration
    );

    if (parsed != 5) {
        send_error("BAD_PACKET");
        return;
    }

    if (!std::isfinite(simulation_time) ||
        !std::isfinite(altitude) ||
        !std::isfinite(velocity) ||
        !std::isfinite(acceleration)) {
        send_error("NONFINITE_VALUE");
        return;
    }

    const unsigned long calculation_start_us = micros();

    const double deployment_percent = calculate_deployment_percent(
        altitude,
        velocity,
        TARGET_APOGEE_M,
        CONTROLLER_DT_S,
        controller_state
    );

    const unsigned long calculation_time_us =
        micros() - calculation_start_us;

    if (!std::isfinite(deployment_percent) ||
        deployment_percent < 0.0 ||
        deployment_percent > 100.0) {
        reset_controller();
        send_error("INVALID_COMMAND");
        return;
    }

    // Response format: CMD,sequence,deployment_percent,calculation_time_us
    Serial.print("CMD,");
    Serial.print(sequence);
    Serial.print(",");
    Serial.print(deployment_percent, 3);
    Serial.print(",");
    Serial.println(calculation_time_us);

    last_state_ms = millis();
    received_state = true;
    timeout_reported = false;
}

void process_packet(char* packet) {
    if (std::strcmp(packet, "PING") == 0) {
        Serial.println("PONG");
        return;
    }

    if (std::strcmp(packet, "INFO") == 0) {
        send_ready();
        return;
    }

    if (std::strcmp(packet, "RESET") == 0) {
        reset_controller();
        received_state = false;
        timeout_reported = false;
        Serial.println("STATUS,RESET_OK");
        return;
    }

    process_state_packet(packet);
}

void read_serial_packets() {
    while (Serial.available() > 0) {
        const char received = static_cast<char>(Serial.read());

        if (received == '\r') {
            continue;
        }

        if (received == '\n') {
            rx_buffer[rx_index] = '\0';

            if (rx_index > 0) {
                process_packet(rx_buffer);
            }

            rx_index = 0;
            continue;
        }

        if (rx_index < RX_BUFFER_SIZE - 1) {
            rx_buffer[rx_index++] = received;
        } else {
            rx_index = 0;
            send_error("BUFFER_OVERFLOW");
        }
    }
}

/** Clear controller memory after a 250 ms gap in state telemetry. */
void check_communication_timeout() {
    if (received_state &&
        !timeout_reported &&
        millis() - last_state_ms > STATE_TIMEOUT_MS) {
        reset_controller();
        Serial.println("STATUS,TIMEOUT");
        timeout_reported = true;
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(500);
    send_ready();
}

void loop() {
    read_serial_packets();
    check_communication_timeout();
}
