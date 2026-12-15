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

// Table surface as a normalized image y (-1 top .. +1 bottom) from $TT_TABLE_Y,
// used to predict bounces. Unset = no bounce prediction.
TrajectoryPredictor::Config predictorConfig() {
    TrajectoryPredictor::Config config;
    if (const char* env = std::getenv("TT_TABLE_Y")) {
        char* end = nullptr;
        const double value = std::strtod(env, &end);
        if (end != env && *end == '\0' && value >= -1.0 && value <= 1.0) {
            config.table_y = value;
        } else {
            std::cerr << "Ignoring TT_TABLE_Y='" << env << "' (expected a number from -1 to 1)\n";
        }
    }
    return config;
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
        TrajectoryPredictor predictor(predictorConfig());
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

        // Detection can flicker for a frame or two; only treat the ball as
        // gone (and the next sighting as a new ball) after this many misses.
        constexpr int kFramesBeforeBallLost = 4;
        int missed_frames = 0;

        std::size_t shot_index = 0;        // position in the routine
        bool shot_taken_for_ball = false;  // one shot per ball in view
        std::int64_t next_send_allowed_ms = 0;

        while (g_running) {
            cv::Mat frame;
            camera >> frame;

            if (frame.empty()) {
                if (++empty_frames >= kMaxConsecutiveEmptyFrames) {
                    std::cerr << "Camera stopped returning frames\n";
                    return 1;
                }
                predictor.reset();
                shot_taken_for_ball = false;
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                continue;
            }
            empty_frames = 0;

            const std::int64_t now = nowMs();
            const std::optional<BallObservation> current = vision.detectBall(frame, now);

            if (!current) {
                // No ball in view: send nothing. Once it has been gone for a
                // few frames, start a fresh track (and a fresh shot) for the
                // next ball.
                if (++missed_frames >= kFramesBeforeBallLost) {
                    predictor.reset();
                    shot_taken_for_ball = false;
                }
                continue;
            }
            missed_frames = 0;

            predictor.addObservation(*current);

            // Take one shot per ball, once there is enough history to predict
            // its path. The Arduino blocks for DWELL ms after each command, so
            // also wait until it is ready; otherwise commands queue up and lag.
            if (!shot_taken_for_ball && now >= next_send_allowed_ms) {
                if (const auto state = predictor.predict()) {
                    const ShotCommand command = planner.computeReturnCommand(routine, *state, shot_index);
                    robot.send(command);
                    ++shot_index;
                    shot_taken_for_ball = true;
                    next_send_allowed_ms = now + command.dwell_ms;
                }
            }
        }

        std::cerr << "Stopping.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << "\n";
        return 1;
    }
}
