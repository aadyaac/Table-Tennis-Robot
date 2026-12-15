#include "robot_controller.hpp"
#include "routine_manager.hpp"
#include "trajectory.hpp"
#include "vision_pipeline.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <optional>
#include <opencv2/videoio.hpp>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_running{true};

void handleStopSignal(int) {
    g_running = false;
}

std::int64_t nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

// Serial port: first command-line argument, else $TT_SERIAL_PORT, else /dev/ttyUSB0.
std::string serialPortFrom(int argc, char** argv) {
    if (argc > 1) {
        return argv[1];
    }
    if (const char* env = std::getenv("TT_SERIAL_PORT")) {
        return env;
    }
    return "/dev/ttyUSB0";
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handleStopSignal);
    std::signal(SIGTERM, handleStopSignal);

    try {
        VisionPipeline vision;
        TrajectoryPredictor predictor;
        RoutineManager planner;

        const std::string port = serialPortFrom(argc, argv);
        std::cerr << "Connecting to robot on " << port << "...\n";
        RobotController robot(port);

        const TrainingRoutine routine = planner.defaultRoutine();

        cv::VideoCapture camera(0);
        if (!camera.isOpened()) {
            std::cerr << "Unable to open camera feed\n";
            return 1;
        }

        std::cerr << "Running routine '" << routine.name << "'. Press Ctrl+C to stop.\n";

        constexpr int kMaxConsecutiveEmptyFrames = 30;
        int empty_frames = 0;

        std::optional<BallObservation> previous;
        std::int64_t next_send_allowed_ms = 0;

        while (g_running) {
            cv::Mat frame;
            camera >> frame;

            if (frame.empty()) {
                if (++empty_frames >= kMaxConsecutiveEmptyFrames) {
                    std::cerr << "Camera stopped returning frames\n";
                    return 1;
                }
                previous.reset();
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                continue;
            }
            empty_frames = 0;

            const std::int64_t now = nowMs();
            const std::optional<BallObservation> current = vision.detectBall(frame, now);

            if (!current) {
                // No ball in view: send nothing, and don't compute a velocity
                // across the gap once the ball reappears.
                previous.reset();
                continue;
            }

            // The Arduino blocks for DWELL ms after each command, so only send
            // a new one once it is ready; otherwise commands queue up and lag.
            if (previous && now >= next_send_allowed_ms) {
                const TrajectoryState state = predictor.estimate(*previous, *current);
                const ShotCommand command = planner.computeReturnCommand(routine, state);
                robot.send(command);
                next_send_allowed_ms = now + command.dwell_ms;
            }

            previous = current;
        }

        std::cerr << "Stopping.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << "\n";
        return 1;
    }
}
