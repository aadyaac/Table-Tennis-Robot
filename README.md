# Software Interface for Table Tennis Robot

A C++/OpenCV software interface for designing custom training routines for a table tennis robot. The system captures ball motion, predicts trajectories, computes return targets, and streams actuation commands to an Arduino-backed robot controller.

## Highlights
- **Custom routine programming** with a configurable sequence of shots and timing constraints.
- **Computer vision pipeline** for ball detection and trajectory estimation using OpenCV.
- **Return-path computation** to simulate live gameplay and adaptive response.
- **AWS-ready deployment** using Docker for EC2-hosted control logic.
- **Arduino integration** via serial command protocol optimized for low-latency control loops.

## Architecture
1. `VisionPipeline` reads frames and detects the ball, as a position relative to the image centre (-1 to +1 on each axis).
2. `TrajectoryPredictor` fits a path through the ball's last few positions (a straight line sideways, a gravity curve vertically once there's enough history) and predicts where it will be 180 ms ahead, including a bounce if the table line is set (`TT_TABLE_Y`).
3. `RoutineManager` takes the routine's shots in order, one per ball, and nudges each toward the predicted position in adaptive mode.
4. `RobotController` writes commands (`PAN=..;TILT=..;PWM=..;DWELL=..`, see `config/protocol.md`) to the Arduino over serial at 115200 baud.

## Build (Local)
```bash
cmake -S . -B build
cmake --build build
./build/tt_robot              # uses /dev/ttyUSB0
./build/tt_robot /dev/ttyACM0 # or pass the Arduino's serial port (or set TT_SERIAL_PORT)
ctest --test-dir build --output-on-failure  # unit tests
```

To predict bounces, set `TT_TABLE_Y` to the table surface's height in the image, from -1 (top edge) to 1 (bottom edge), e.g. `TT_TABLE_Y=0.6 ./build/tt_robot`.

The program runs until Ctrl+C. It waits 2 s after opening the serial port while the Arduino resets, sends nothing when no ball is in view, takes one shot per ball, and sends at most one command per `DWELL` period so commands don't pile up on the Arduino.

## Deploy on EC2
```bash
docker build -t tt-robot:latest .
docker run --rm -it --device=/dev/ttyUSB0 --device=/dev/video0 tt-robot:latest
```

See `scripts/ec2_setup.sh` and `docker-compose.yml` for a reproducible cloud setup.

## Arduino
Upload `arduino/robot_controller.ino` to an Arduino-compatible board controlling pan/tilt servos + launcher motor.
