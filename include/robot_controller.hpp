#pragma once

#include "types.hpp"
#include <string>

// Owns the serial link to the Arduino (115200 baud, 8N1, raw mode).
// The constructor opens and configures the port and throws std::runtime_error
// if that fails, so a running RobotController always has a live connection.
class RobotController {
public:
    explicit RobotController(std::string serial_port, int baud = 115200);
    ~RobotController();

    RobotController(const RobotController&) = delete;
    RobotController& operator=(const RobotController&) = delete;

    std::string encode(const ShotCommand& command) const;

    // Writes one encoded command to the serial port. Throws std::runtime_error
    // if the write fails (e.g. the USB cable was unplugged).
    void send(const ShotCommand& command);

private:
    void writeAll(const std::string& payload);

    std::string serial_port_;
    int fd_ = -1;
};
