#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

#include "physics_engine.h"
#include "pid_controller.h"

namespace {

constexpr double TARGET_APOGEE = 220.0;
constexpr double BURNOUT_ALTITUDE = 141.048;
constexpr double BURNOUT_VELOCITY = 49.419;
constexpr double DT = 0.05;
constexpr double RAMP_DURATION = 0.0;
constexpr double NOISE_INTENSITY = 0.5;
constexpr int COMMAND_TIMEOUT_MS = 250;

const double CAM_SERVO_TABLE[46] = {
    0.00, 0.47, 0.94, 1.41, 1.88, 2.35, 2.83, 3.29, 3.77, 4.25,
    4.73, 5.21, 5.69, 6.17, 6.65, 7.13, 7.61, 8.10, 8.58, 9.06,
    9.54, 10.02, 10.50, 10.98, 11.46, 11.94, 12.41, 12.89, 13.36,
    13.83, 14.30, 14.77, 15.24, 15.70, 16.16, 16.62, 17.08, 17.53,
    17.98, 18.43, 18.88, 19.32, 19.75, 20.19, 20.62, 21.04
};

struct ControllerCommand {
    double flap_angle = 0.0;
    unsigned long calculation_time_us = 0;
    unsigned long round_trip_time_us = 0;
};

class ControllerLink {
public:
    virtual ~ControllerLink() = default;

    virtual ControllerCommand request_command(
        unsigned long sequence,
        double simulation_time,
        double altitude,
        double velocity,
        double acceleration
    ) = 0;

    virtual const char* mode_name() const = 0;
};

double get_servo_angle_from_cam(double flap_angle) {
    flap_angle = std::max(0.0, std::min(45.0, flap_angle));
    const int index = static_cast<int>(flap_angle);

    if (index >= 45) {
        return CAM_SERVO_TABLE[45];
    }

    const double weight = flap_angle - index;
    return CAM_SERVO_TABLE[index] * (1.0 - weight) +
           CAM_SERVO_TABLE[index + 1] * weight;
}

double get_flap_angle_from_servo(double servo_angle) {
    servo_angle = std::max(0.0, std::min(21.04, servo_angle));

    for (int index = 0; index < 45; ++index) {
        if (servo_angle >= CAM_SERVO_TABLE[index] &&
            servo_angle <= CAM_SERVO_TABLE[index + 1]) {
            const double range =
                CAM_SERVO_TABLE[index + 1] - CAM_SERVO_TABLE[index];
            const double weight =
                (servo_angle - CAM_SERVO_TABLE[index]) / range;
            return static_cast<double>(index) + weight;
        }
    }

    return 45.0;
}

class MockControllerLink final : public ControllerLink {
public:
    ControllerCommand request_command(
        unsigned long,
        double,
        double altitude,
        double velocity,
        double
    ) override {
        const auto start = std::chrono::steady_clock::now();

        ControllerCommand command;
        command.flap_angle = calculate_control_effort(
            altitude,
            velocity,
            TARGET_APOGEE,
            DT,
            controller_state_
        );

        const auto end = std::chrono::steady_clock::now();
        command.calculation_time_us = static_cast<unsigned long>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                end - start
            ).count()
        );
        command.round_trip_time_us = command.calculation_time_us;
        return command;
    }

    const char* mode_name() const override {
        return "MOCK (controller running on host)";
    }

private:
    PIDState controller_state_{};
};

#ifdef _WIN32

std::string windows_error_message(DWORD error_code) {
    char* message_buffer = nullptr;
    const DWORD message_size = FormatMessageA(
        FORMAT_MESSAGE_ALLOCATE_BUFFER |
            FORMAT_MESSAGE_FROM_SYSTEM |
            FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr,
        error_code,
        0,
        reinterpret_cast<LPSTR>(&message_buffer),
        0,
        nullptr
    );

    std::string message;
    if (message_size > 0 && message_buffer != nullptr) {
        message.assign(message_buffer, message_size);
        LocalFree(message_buffer);

        while (!message.empty() &&
               (message.back() == '\r' || message.back() == '\n')) {
            message.pop_back();
        }
    } else {
        message = "Windows error " + std::to_string(error_code);
    }

    return message;
}

std::string normalize_windows_port_name(const std::string& device_path) {
    if (device_path.rfind("\\\\.\\", 0) == 0) {
        return device_path;
    }

    return "\\\\.\\" + device_path;
}

class SerialPort {
public:
    explicit SerialPort(const std::string& device_path) {
        const std::string windows_port =
            normalize_windows_port_name(device_path);

        file_handle_ = CreateFileA(
            windows_port.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            0,
            nullptr,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            nullptr
        );

        if (file_handle_ == INVALID_HANDLE_VALUE) {
            throw std::runtime_error(
                "Could not open serial port " + device_path + ": " +
                windows_error_message(GetLastError())
            );
        }

        DCB options{};
        options.DCBlength = sizeof(options);
        if (!GetCommState(file_handle_, &options)) {
            const std::string message =
                windows_error_message(GetLastError());
            CloseHandle(file_handle_);
            file_handle_ = INVALID_HANDLE_VALUE;
            throw std::runtime_error(
                "Could not read serial port settings: " + message
            );
        }

        options.BaudRate = CBR_115200;
        options.ByteSize = 8;
        options.Parity = NOPARITY;
        options.StopBits = ONESTOPBIT;
        options.fBinary = TRUE;
        options.fParity = FALSE;
        options.fOutxCtsFlow = FALSE;
        options.fOutxDsrFlow = FALSE;
        options.fDtrControl = DTR_CONTROL_ENABLE;
        options.fDsrSensitivity = FALSE;
        options.fOutX = FALSE;
        options.fInX = FALSE;
        options.fRtsControl = RTS_CONTROL_ENABLE;

        if (!SetCommState(file_handle_, &options)) {
            const std::string message =
                windows_error_message(GetLastError());
            CloseHandle(file_handle_);
            file_handle_ = INVALID_HANDLE_VALUE;
            throw std::runtime_error(
                "Could not configure serial port: " + message
            );
        }

        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = MAXDWORD;
        timeouts.ReadTotalTimeoutMultiplier = 0;
        timeouts.ReadTotalTimeoutConstant = 0;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        timeouts.WriteTotalTimeoutConstant = 1000;

        if (!SetCommTimeouts(file_handle_, &timeouts)) {
            const std::string message =
                windows_error_message(GetLastError());
            CloseHandle(file_handle_);
            file_handle_ = INVALID_HANDLE_VALUE;
            throw std::runtime_error(
                "Could not configure serial timeouts: " + message
            );
        }

        SetupComm(file_handle_, 4096, 4096);
        PurgeComm(file_handle_, PURGE_RXCLEAR | PURGE_TXCLEAR);
    }

    ~SerialPort() {
        if (file_handle_ != INVALID_HANDLE_VALUE) {
            CloseHandle(file_handle_);
        }
    }

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    void write_line(const std::string& line) {
        const std::string message = line + "\n";
        size_t written = 0;

        while (written < message.size()) {
            DWORD count = 0;
            const DWORD remaining = static_cast<DWORD>(
                message.size() - written
            );

            if (!WriteFile(
                    file_handle_,
                    message.data() + written,
                    remaining,
                    &count,
                    nullptr
                )) {
                throw std::runtime_error(
                    "Serial write failed: " +
                    windows_error_message(GetLastError())
                );
            }

            if (count == 0) {
                throw std::runtime_error("Timed out writing to Teensy");
            }

            written += static_cast<size_t>(count);
        }
    }

    bool read_line(std::string& line, int timeout_ms) {
        using Clock = std::chrono::steady_clock;
        const auto deadline = Clock::now() +
            std::chrono::milliseconds(timeout_ms);

        while (Clock::now() < deadline) {
            const size_t newline = pending_input_.find('\n');
            if (newline != std::string::npos) {
                line = pending_input_.substr(0, newline);
                pending_input_.erase(0, newline + 1);
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                return true;
            }

            char buffer[128];
            DWORD count = 0;
            if (!ReadFile(
                    file_handle_,
                    buffer,
                    static_cast<DWORD>(sizeof(buffer)),
                    &count,
                    nullptr
                )) {
                throw std::runtime_error(
                    "Serial read failed: " +
                    windows_error_message(GetLastError())
                );
            }

            if (count > 0) {
                pending_input_.append(buffer, static_cast<size_t>(count));
                if (pending_input_.size() > 1024) {
                    pending_input_.clear();
                    throw std::runtime_error(
                        "Serial receive buffer overflow"
                    );
                }
            } else {
                Sleep(1);
            }
        }

        return false;
    }

private:
    HANDLE file_handle_ = INVALID_HANDLE_VALUE;
    std::string pending_input_;
};

#else

class SerialPort {
public:
    explicit SerialPort(const std::string& device_path) {
        file_descriptor_ = open(
            device_path.c_str(),
            O_RDWR | O_NOCTTY | O_NONBLOCK
        );

        if (file_descriptor_ < 0) {
            throw std::runtime_error(
                "Could not open serial port " + device_path + ": " +
                std::strerror(errno)
            );
        }

        termios options{};
        if (tcgetattr(file_descriptor_, &options) != 0) {
            const std::string message = std::strerror(errno);
            close(file_descriptor_);
            file_descriptor_ = -1;
            throw std::runtime_error(
                "Could not read serial port settings: " + message
            );
        }

        cfmakeraw(&options);
        cfsetispeed(&options, B115200);
        cfsetospeed(&options, B115200);
        options.c_cflag |= CLOCAL | CREAD;
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
#ifdef CRTSCTS
        options.c_cflag &= ~CRTSCTS;
#endif

        if (tcsetattr(file_descriptor_, TCSANOW, &options) != 0) {
            const std::string message = std::strerror(errno);
            close(file_descriptor_);
            file_descriptor_ = -1;
            throw std::runtime_error(
                "Could not configure serial port: " + message
            );
        }

        tcflush(file_descriptor_, TCIOFLUSH);
    }

    ~SerialPort() {
        if (file_descriptor_ >= 0) {
            close(file_descriptor_);
        }
    }

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    void write_line(const std::string& line) {
        const std::string message = line + "\n";
        size_t written = 0;

        while (written < message.size()) {
            pollfd descriptor{};
            descriptor.fd = file_descriptor_;
            descriptor.events = POLLOUT;

            const int poll_result = poll(&descriptor, 1, 1000);
            if (poll_result <= 0) {
                throw std::runtime_error("Timed out writing to Teensy");
            }

            const ssize_t count = write(
                file_descriptor_,
                message.data() + written,
                message.size() - written
            );

            if (count > 0) {
                written += static_cast<size_t>(count);
            } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
                throw std::runtime_error(
                    "Serial write failed: " + std::string(std::strerror(errno))
                );
            }
        }
    }

    bool read_line(std::string& line, int timeout_ms) {
        using Clock = std::chrono::steady_clock;
        const auto deadline = Clock::now() +
            std::chrono::milliseconds(timeout_ms);

        while (Clock::now() < deadline) {
            const size_t newline = pending_input_.find('\n');
            if (newline != std::string::npos) {
                line = pending_input_.substr(0, newline);
                pending_input_.erase(0, newline + 1);
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                return true;
            }

            const auto remaining = std::chrono::duration_cast<
                std::chrono::milliseconds
            >(deadline - Clock::now());
            const int remaining_ms = std::max(
                1,
                static_cast<int>(remaining.count())
            );

            pollfd descriptor{};
            descriptor.fd = file_descriptor_;
            descriptor.events = POLLIN;

            const int poll_result = poll(&descriptor, 1, remaining_ms);
            if (poll_result == 0) {
                return false;
            }
            if (poll_result < 0) {
                if (errno == EINTR) {
                    continue;
                }
                throw std::runtime_error(
                    "Serial read failed: " + std::string(std::strerror(errno))
                );
            }

            char buffer[128];
            const ssize_t count = read(
                file_descriptor_,
                buffer,
                sizeof(buffer)
            );

            if (count > 0) {
                pending_input_.append(buffer, static_cast<size_t>(count));
                if (pending_input_.size() > 1024) {
                    pending_input_.clear();
                    throw std::runtime_error("Serial receive buffer overflow");
                }
            } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
                throw std::runtime_error(
                    "Serial read failed: " + std::string(std::strerror(errno))
                );
            }
        }

        return false;
    }

private:
    int file_descriptor_ = -1;
    std::string pending_input_;
};

#endif

class TeensyControllerLink final : public ControllerLink {
public:
    explicit TeensyControllerLink(const std::string& device_path)
        : port_(device_path) {
        perform_handshake();
    }

    ControllerCommand request_command(
        unsigned long sequence,
        double simulation_time,
        double altitude,
        double velocity,
        double acceleration
    ) override {
        std::ostringstream packet;
        packet << std::fixed << std::setprecision(6)
               << "STATE," << sequence << ","
               << simulation_time << ","
               << altitude << ","
               << velocity << ","
               << acceleration;

        const auto round_trip_start = std::chrono::steady_clock::now();
        port_.write_line(packet.str());

        const auto deadline = round_trip_start +
            std::chrono::milliseconds(COMMAND_TIMEOUT_MS);

        while (std::chrono::steady_clock::now() < deadline) {
            const int remaining_ms = milliseconds_until(deadline);
            std::string response;
            if (!port_.read_line(response, remaining_ms)) {
                break;
            }

            if (response.rfind("ERR,", 0) == 0) {
                throw std::runtime_error("Teensy reported: " + response);
            }

            unsigned long received_sequence = 0;
            unsigned long calculation_time_us = 0;
            double flap_angle = 0.0;
            char trailing = '\0';
            const int parsed = std::sscanf(
                response.c_str(),
                "CMD,%lu,%lf,%lu%c",
                &received_sequence,
                &flap_angle,
                &calculation_time_us,
                &trailing
            );

            if (parsed != 3 || received_sequence != sequence) {
                continue;
            }

            if (!std::isfinite(flap_angle) ||
                flap_angle < 0.0 || flap_angle > 45.0) {
                throw std::runtime_error(
                    "Teensy returned an invalid flap angle"
                );
            }

            const auto round_trip_end = std::chrono::steady_clock::now();
            ControllerCommand command;
            command.flap_angle = flap_angle;
            command.calculation_time_us = calculation_time_us;
            command.round_trip_time_us = static_cast<unsigned long>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    round_trip_end - round_trip_start
                ).count()
            );
            return command;
        }

        throw std::runtime_error(
            "No CMD response from Teensy within 250 ms"
        );
    }

    const char* mode_name() const override {
        return "HARDWARE (controller running on Teensy)";
    }

private:
    using Clock = std::chrono::steady_clock;

    static int milliseconds_until(const Clock::time_point& deadline) {
        return std::max(
            1,
            static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    deadline - Clock::now()
                ).count()
            )
        );
    }

    void wait_for_response(
        const std::string& expected,
        int timeout_ms
    ) {
        const auto deadline = Clock::now() +
            std::chrono::milliseconds(timeout_ms);

        while (Clock::now() < deadline) {
            std::string response;
            if (!port_.read_line(response, milliseconds_until(deadline))) {
                break;
            }

            if (response == expected) {
                return;
            }

            if (response.rfind("ERR,", 0) == 0) {
                throw std::runtime_error("Teensy reported: " + response);
            }
        }

        throw std::runtime_error(
            "Expected '" + expected + "' from Teensy, but it did not arrive"
        );
    }

    void perform_handshake() {
        port_.write_line("PING");
        wait_for_response("PONG", 3000);
        port_.write_line("RESET");
        wait_for_response("STATUS,RESET_OK", 1000);
    }

    SerialPort port_;
};

void print_usage(const char* program_name) {
    std::cout
        << "Usage:\n"
        << "  " << program_name << " --mock\n"
        << "  " << program_name << " --port ";
#ifdef _WIN32
    std::cout << "COM3\n\n";
#else
    std::cout << "/dev/cu.usbmodemXXXX\n\n";
#endif
    std::cout
        << "--mock runs the complete real-time simulation without hardware.\n"
        << "--port sends STATE packets to the Teensy and waits for CMD packets.\n";
}

std::unique_ptr<ControllerLink> create_controller_link(
    int argument_count,
    char* arguments[]
) {
    if (argument_count == 2 &&
        std::string(arguments[1]) == "--mock") {
        return std::make_unique<MockControllerLink>();
    }

    if (argument_count == 3 &&
        std::string(arguments[1]) == "--port") {
        return std::make_unique<TeensyControllerLink>(arguments[2]);
    }

    return nullptr;
}

int run_simulation(ControllerLink& controller) {
    std::srand(static_cast<unsigned int>(std::time(nullptr)));

    double altitude = BURNOUT_ALTITUDE;
    double velocity = BURNOUT_VELOCITY;
    double acceleration = -GRAVITY -
        calculate_drag(0.0, altitude, velocity) / VEHICLE_MASS;
    double actual_servo_angle = 0.0;
    double actual_flap_angle = 0.0;

    std::ofstream log_file("hil_serial_flight_log.csv");
    if (!log_file.is_open()) {
        std::cerr << "Error: Could not open hil_serial_flight_log.csv\n";
        return 1;
    }

    log_file
        << "Time(s),Alt(m),Vel(m/s),Accel(m/s2),Unbraked_Pred(m),"
        << "Controller_Command(deg),Actual_Flap(deg),Actual_Servo(deg),"
        << "Controller_Time(us),Round_Trip_Time(us)\n";
    log_file << std::fixed << std::setprecision(6);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "Starting 20 Hz HIL simulation\n";
    std::cout << "Controller mode: " << controller.mode_name() << "\n";

    using Clock = std::chrono::steady_clock;
    const auto simulation_start = Clock::now();
    auto next_tick = simulation_start;
    unsigned long sequence = 0;

    for (int step = 0; step < 400; ++step) {
        const double simulation_time = step * DT;
        const double unbraked_prediction =
            predict_apogee(0.0, altitude, velocity);

        const ControllerCommand command = controller.request_command(
            sequence,
            simulation_time,
            altitude,
            velocity,
            acceleration
        );

        const double ramp_factor = RAMP_DURATION > 0.0
            ? std::min(1.0, simulation_time / RAMP_DURATION)
            : 1.0;
        const double maximum_control_effort = 45.0 * ramp_factor;
        const double desired_flap_angle = std::max(
            0.0,
            std::min(maximum_control_effort, command.flap_angle)
        );

        const double desired_servo_angle =
            get_servo_angle_from_cam(desired_flap_angle);
        actual_servo_angle = slew_rate_limiter(
            desired_servo_angle,
            actual_servo_angle,
            DT
        );
        actual_flap_angle =
            get_flap_angle_from_servo(actual_servo_angle);

        log_file
            << simulation_time << ","
            << altitude << ","
            << velocity << ","
            << acceleration << ","
            << unbraked_prediction << ","
            << desired_flap_angle << ","
            << actual_flap_angle << ","
            << actual_servo_angle << ","
            << command.calculation_time_us << ","
            << command.round_trip_time_us << "\n";

        if (step % 10 == 0) {
            std::cout
                << "T: " << simulation_time << "s"
                << " | Alt: " << altitude << "m"
                << " | Pred: " << unbraked_prediction << "m"
                << " | Flap: " << actual_flap_angle << " deg"
                << " | RTT: " << command.round_trip_time_us << " us\n";
        }

        if (velocity <= 0.0) {
            break;
        }

        double drag_force =
            calculate_drag(actual_flap_angle, altitude, velocity);
        const double random_unit =
            static_cast<double>(std::rand()) / RAND_MAX;
        const double noise_factor =
            1.0 + random_unit * (NOISE_INTENSITY * 2.0) - NOISE_INTENSITY;
        drag_force *= noise_factor;

        acceleration = -GRAVITY - drag_force / VEHICLE_MASS;
        velocity += acceleration * DT;
        altitude += velocity * DT;

        ++sequence;
        next_tick += std::chrono::milliseconds(50);
        std::this_thread::sleep_until(next_tick);
    }

    const double real_elapsed = std::chrono::duration<double>(
        Clock::now() - simulation_start
    ).count();
    const double error = altitude - TARGET_APOGEE;

    std::cout
        << "\n--- FINAL APOGEE: " << altitude << " m ("
        << altitude * 3.28084 << " ft) ---\n"
        << "Target: " << TARGET_APOGEE << " m | Error: "
        << error << " m\n"
        << "Real elapsed time: " << real_elapsed << " s\n"
        << "Log: hil_serial_flight_log.csv\n";

    return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        std::unique_ptr<ControllerLink> controller =
            create_controller_link(argc, argv);

        if (!controller) {
            print_usage(argv[0]);
            return argc == 2 && std::string(argv[1]) == "--help" ? 0 : 1;
        }

        return run_simulation(*controller);
    } catch (const std::exception& error) {
        std::cerr << "HIL error: " << error.what() << "\n";
        return 1;
    }
}
