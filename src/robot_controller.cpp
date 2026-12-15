#include "robot_controller.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace {

speed_t toSpeed(int baud) {
    switch (baud) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        default: throw std::invalid_argument("Unsupported baud rate: " + std::to_string(baud));
    }
}

std::runtime_error serialError(const std::string& what, const std::string& port) {
    return std::runtime_error(what + " " + port + ": " + std::strerror(errno));
}

}  // namespace

RobotController::RobotController(std::string serial_port, int baud)
    : serial_port_(std::move(serial_port)) {
    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd_ < 0) {
        throw serialError("Unable to open serial port", serial_port_);
    }

    termios tty{};
    if (::tcgetattr(fd_, &tty) != 0) {
        const auto err = serialError("Unable to read serial settings for", serial_port_);
        ::close(fd_);
        throw err;
    }

    ::cfmakeraw(&tty);                 // 8 data bits, no parity, no echo, no line processing
    tty.c_cflag &= ~CSTOPB;            // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;           // no hardware flow control
    tty.c_cflag |= CLOCAL | CREAD;     // ignore modem lines, enable receiver
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    const speed_t speed = toSpeed(baud);
    ::cfsetispeed(&tty, speed);
    ::cfsetospeed(&tty, speed);

    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
        const auto err = serialError("Unable to configure serial port", serial_port_);
        ::close(fd_);
        throw err;
    }

    // Opening the port toggles DTR, which resets most Arduino boards. Give the
    // bootloader time to hand over to the sketch, then drop anything it printed.
    std::this_thread::sleep_for(std::chrono::seconds(2));
    ::tcflush(fd_, TCIOFLUSH);
}

RobotController::~RobotController() {
    if (fd_ >= 0) {
        ::tcdrain(fd_);
        ::close(fd_);
    }
}

std::string RobotController::encode(const ShotCommand& command) const {
    std::ostringstream buffer;
    buffer << std::fixed << std::setprecision(2)
           << "PAN=" << command.pan_deg
           << ";TILT=" << command.tilt_deg
           << ";PWM=" << command.launcher_pwm
           << ";DWELL=" << command.dwell_ms
           << "\n";
    return buffer.str();
}

void RobotController::send(const ShotCommand& command) {
    writeAll(encode(command));
}

void RobotController::writeAll(const std::string& payload) {
    const char* data = payload.data();
    std::size_t remaining = payload.size();

    while (remaining > 0) {
        const ssize_t written = ::write(fd_, data, remaining);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw serialError("Serial write failed on", serial_port_);
        }
        data += written;
        remaining -= static_cast<std::size_t>(written);
    }
}
