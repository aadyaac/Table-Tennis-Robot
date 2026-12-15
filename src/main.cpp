#include "overlay.hpp"
#include "robot_controller.hpp"
#include "routine_manager.hpp"
#include "trajectory.hpp"
#include "vision_pipeline.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <numeric>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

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

const char* kUsage = R"(Usage: tt_robot [options] [serial-port]

Input (default: camera 0)
  --camera N         use camera number N (0 is usually the built-in webcam)
  --video FILE       read a recorded video instead of a camera

Robot
  --port DEV         Arduino serial port (default: $TT_SERIAL_PORT or /dev/ttyUSB0)
  --no-robot         don't connect to an Arduino; print each shot instead

Seeing what it does
  --show             open a window with the ball, predicted path and shots drawn on
                     (keys: q or Esc quit, space pause, m show colour mask)
  --output FILE      save that annotated video to FILE (.mp4 or .avi)

Tuning
  --ball orange|white  ball colour to look for (default: orange)
  --table-y Y        table surface height in the image, -1 (top) to 1 (bottom),
                     to predict bounces (default: $TT_TABLE_Y, else off)
  -h, --help         show this help
)";

struct Options {
    std::optional<int> camera;
    std::string video;
    std::string port;
    bool no_robot = false;
    bool show = false;
    std::string output;
    std::string ball = "orange";
    std::optional<double> table_y;
};

double parseTableY(const std::string& text) {
    std::size_t used = 0;
    double value = 0;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used != text.size() || value < -1.0 || value > 1.0) {
        throw std::invalid_argument("table height must be a number from -1 to 1, got '" + text + "'");
    }
    return value;
}

Options parseOptions(int argc, char** argv) {
    Options o;
    auto needValue = [&](int& i) -> std::string {
        if (i + 1 >= argc) {
            throw std::invalid_argument(std::string(argv[i]) + " needs a value");
        }
        return argv[++i];
    };
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            std::cout << kUsage;
            std::exit(0);
        } else if (a == "--camera") {
            o.camera = std::stoi(needValue(i));
        } else if (a == "--video") {
            o.video = needValue(i);
        } else if (a == "--port") {
            o.port = needValue(i);
        } else if (a == "--no-robot") {
            o.no_robot = true;
        } else if (a == "--show") {
            o.show = true;
        } else if (a == "--output") {
            o.output = needValue(i);
        } else if (a == "--ball") {
            o.ball = needValue(i);
            if (o.ball != "orange" && o.ball != "white") {
                throw std::invalid_argument("--ball must be orange or white");
            }
        } else if (a == "--table-y") {
            o.table_y = parseTableY(needValue(i));
        } else if (!a.empty() && a[0] != '-' && o.port.empty()) {
            o.port = a;  // old style: tt_robot /dev/ttyACM0
        } else {
            throw std::invalid_argument("unknown option '" + a + "' (see --help)");
        }
    }
    if (!o.video.empty() && o.camera) {
        throw std::invalid_argument("use either --camera or --video, not both");
    }
    if (o.port.empty()) {
        const char* env = std::getenv("TT_SERIAL_PORT");
        o.port = env ? env : "/dev/ttyUSB0";
    }
    if (!o.table_y) {
        if (const char* env = std::getenv("TT_TABLE_Y")) {
            o.table_y = parseTableY(env);
        }
    }
    return o;
}

// Measures how far predictions land from where the ball actually was at the
// predicted time, in pixels.
class PredictionScorer {
public:
    void add(const TrajectoryState& s) { pending_.push_back({s.intercept_time_ms, s.projected_x, s.projected_y}); }
    void clear() { pending_.clear(); }

    // Call with each detected ball; frame_ms is the time between frames.
    void observe(const BallObservation& ball, double frame_ms, const cv::Size& size) {
        const double tol = frame_ms / 2.0 + 1.0;
        std::vector<Pending> keep;
        for (const auto& p : pending_) {
            const double dt = static_cast<double>(ball.timestamp_ms - p.target_ms);
            if (std::abs(dt) <= tol) {
                const double ex = (p.x - ball.x) * size.width / 2.0;
                const double ey = (p.y - ball.y) * size.height / 2.0;
                errors_px_.push_back(std::hypot(ex, ey));
            } else if (dt < 0) {
                keep.push_back(p);  // not due yet
            }
        }
        pending_ = std::move(keep);
        frame_width_ = size.width;
    }

    void report(std::ostream& out, std::int64_t lookahead_ms) const {
        out << "  prediction error, " << lookahead_ms << " ms ahead: ";
        if (errors_px_.empty()) {
            out << "no predictions could be checked (ball not tracked long enough)\n";
            return;
        }
        std::vector<double> e = errors_px_;
        std::sort(e.begin(), e.end());
        const double median = e[e.size() / 2];
        const double mean = std::accumulate(e.begin(), e.end(), 0.0) / static_cast<double>(e.size());
        out << "median " << std::lround(median) << " px, mean " << std::lround(mean) << " px";
        if (frame_width_ > 0) {
            out << " (median " << std::lround(100.0 * median / frame_width_) << "% of frame width)";
        }
        out << " over " << e.size() << " checked predictions\n";
    }

private:
    struct Pending {
        std::int64_t target_ms;
        double x;
        double y;
    };
    std::vector<Pending> pending_;
    std::vector<double> errors_px_;
    int frame_width_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handleStopSignal);
    std::signal(SIGTERM, handleStopSignal);

    try {
        const Options opt = parseOptions(argc, argv);
        const bool from_file = !opt.video.empty();
        const bool annotate = opt.show || !opt.output.empty();

        VisionPipeline vision(opt.ball == "white" ? BallColor::white() : BallColor::orange());
        TrajectoryPredictor::Config predictor_config;
        if (opt.table_y) {
            predictor_config.table_y = *opt.table_y;
        }
        TrajectoryPredictor predictor(predictor_config);
        RoutineManager planner;
        const TrainingRoutine routine = planner.defaultRoutine();

        std::unique_ptr<RobotController> robot;
        if (opt.no_robot) {
            std::cerr << "No robot: shots will be printed, not sent.\n";
        } else {
            std::cerr << "Connecting to robot on " << opt.port << "...\n";
            robot = std::make_unique<RobotController>(opt.port);
        }

        cv::VideoCapture source;
        if (from_file) {
            source.open(opt.video);
        } else {
            source.open(opt.camera.value_or(0));
        }
        if (!source.isOpened()) {
            std::cerr << (from_file ? "Unable to open video file " + opt.video : std::string("Unable to open camera feed"))
                      << "\n";
            return 1;
        }

        double source_fps = source.get(cv::CAP_PROP_FPS);
        if (!(source_fps > 1.0 && source_fps < 1000.0)) {
            source_fps = 30.0;
        }
        const double frame_ms = 1000.0 / source_fps;

        std::cerr << "Running routine '" << routine.name << "'"
                  << (from_file ? " on " + opt.video : std::string(" on the camera"))
                  << ". Press " << (opt.show ? "q in the window or " : "") << "Ctrl+C to stop.\n";

        cv::VideoWriter writer;
        const std::string window = "Table Tennis Robot";
        bool paused = false;
        bool show_mask = false;

        constexpr int kMaxConsecutiveEmptyFrames = 30;
        int empty_frames = 0;

        // Detection can flicker for a frame or two; only treat the ball as
        // gone (and the next sighting as a new ball) after this many misses.
        constexpr int kFramesBeforeBallLost = 4;
        int missed_frames = 0;

        std::size_t shot_index = 0;        // position in the routine
        bool shot_taken_for_ball = false;  // one shot per ball in view
        std::int64_t next_send_allowed_ms = 0;
        std::optional<ShotCommand> last_command;

        // Stats for the summary.
        std::size_t frames = 0;
        std::size_t frames_with_ball = 0;
        PredictionScorer scorer;
        const std::int64_t run_start_ms = nowMs();
        std::int64_t last_frame_wall_ms = run_start_ms;
        double display_fps = 0.0;

        cv::Mat frame;
        while (g_running) {
            if (!paused) {
                source >> frame;

                if (frame.empty()) {
                    if (from_file) {
                        break;  // end of the video
                    }
                    if (++empty_frames >= kMaxConsecutiveEmptyFrames) {
                        std::cerr << "Camera stopped returning frames\n";
                        return 1;
                    }
                    predictor.reset();
                    scorer.clear();
                    shot_taken_for_ball = false;
                    std::this_thread::sleep_for(std::chrono::milliseconds(15));
                    continue;
                }
                empty_frames = 0;

                // A recorded video uses its own clock, so results don't depend on
                // how fast this computer processes it.
                const std::int64_t now = from_file
                    ? static_cast<std::int64_t>(std::llround(static_cast<double>(frames) * frame_ms))
                    : nowMs();
                ++frames;

                cv::Mat mask;
                const std::optional<BallObservation> current =
                    vision.detectBall(frame, now, (opt.show && show_mask) ? &mask : nullptr);

                bool shot_this_frame = false;
                if (!current) {
                    // No ball in view: send nothing. Once it has been gone for a
                    // few frames, start a fresh track (and a fresh shot) for the
                    // next ball.
                    if (++missed_frames >= kFramesBeforeBallLost) {
                        predictor.reset();
                        scorer.clear();
                        shot_taken_for_ball = false;
                    }
                } else {
                    missed_frames = 0;
                    ++frames_with_ball;
                    scorer.observe(*current, frame_ms, frame.size());
                    predictor.addObservation(*current);

                    const auto state = predictor.predict();
                    if (state) {
                        scorer.add(*state);
                    }

                    // Take one shot per ball, once there is enough history to
                    // predict its path. The Arduino blocks for DWELL ms after
                    // each command, so also wait until it is ready; otherwise
                    // commands queue up and lag.
                    if (state && !shot_taken_for_ball && now >= next_send_allowed_ms) {
                        const ShotCommand command = planner.computeReturnCommand(routine, *state, shot_index);
                        if (robot) {
                            robot->send(command);
                        } else {
                            std::cout << "[" << now << " ms] shot " << shot_index + 1 << ": "
                                      << "PAN=" << command.pan_deg << " TILT=" << command.tilt_deg
                                      << " PWM=" << command.launcher_pwm << " DWELL=" << command.dwell_ms << "\n";
                        }
                        ++shot_index;
                        shot_taken_for_ball = true;
                        shot_this_frame = true;
                        last_command = command;
                        next_send_allowed_ms = now + command.dwell_ms;
                    }
                }

                if (annotate) {
                    const std::int64_t wall = nowMs();
                    const double inst = wall > last_frame_wall_ms ? 1000.0 / static_cast<double>(wall - last_frame_wall_ms) : 0.0;
                    display_fps = display_fps == 0.0 ? inst : 0.9 * display_fps + 0.1 * inst;
                    last_frame_wall_ms = wall;

                    OverlayInfo info;
                    info.ball = current;
                    info.trail = predictor.history();
                    info.table_y = predictor.config().table_y;
                    info.last_command = last_command;
                    info.shots_fired = shot_index;
                    info.shot_this_frame = shot_this_frame;
                    info.fps = from_file ? source_fps : display_fps;
                    if (current) {
                        info.prediction = predictor.predict();
                        if (info.prediction) {
                            const std::int64_t end = predictor.config().lookahead_ms;
                            for (std::int64_t ms = 0; ms <= end; ms += 10) {
                                if (const auto p = predictor.predictAt(ms)) {
                                    info.predicted_path.push_back({p->projected_x, p->projected_y, p->intercept_time_ms});
                                }
                            }
                        }
                    }

                    if (opt.show && show_mask && !mask.empty()) {
                        cv::cvtColor(mask, frame, cv::COLOR_GRAY2BGR);
                    }
                    drawOverlay(frame, info);

                    if (!opt.output.empty()) {
                        if (!writer.isOpened()) {
                            const bool avi = opt.output.size() >= 4 &&
                                             opt.output.compare(opt.output.size() - 4, 4, ".avi") == 0;
                            const int fourcc = avi ? cv::VideoWriter::fourcc('M', 'J', 'P', 'G')
                                                   : cv::VideoWriter::fourcc('m', 'p', '4', 'v');
                            writer.open(opt.output, fourcc, source_fps, frame.size());
                            if (!writer.isOpened()) {
                                std::cerr << "Unable to write video to " << opt.output
                                          << " (try a .avi file name)\n";
                                return 1;
                            }
                        }
                        writer.write(frame);
                    }
                }
            }

            if (opt.show) {
                if (!frame.empty()) {
                    cv::imshow(window, frame);
                }
                // Play recorded video at roughly its real speed.
                const int wait = from_file && !paused ? std::max(1, static_cast<int>(frame_ms)) : (paused ? 30 : 1);
                const int key = cv::waitKey(wait);
                if (key == 'q' || key == 27) {
                    break;
                } else if (key == ' ') {
                    paused = !paused;
                } else if (key == 'm') {
                    show_mask = !show_mask;
                }
            }
        }

        if (opt.show) {
            cv::destroyAllWindows();
        }

        const double seconds = static_cast<double>(nowMs() - run_start_ms) / 1000.0;
        std::cerr << "\nSummary\n"
                  << "  frames: " << frames;
        if (seconds > 0) {
            std::cerr << " (processed at " << std::lround(static_cast<double>(frames) / seconds) << " fps)";
        }
        std::cerr << "\n  ball detected in: " << frames_with_ball << " frames";
        if (frames > 0) {
            std::cerr << " (" << std::lround(100.0 * static_cast<double>(frames_with_ball) / static_cast<double>(frames))
                      << "%)";
        }
        std::cerr << "\n  shots: " << shot_index << "\n";
        scorer.report(std::cerr, predictor.config().lookahead_ms);
        if (!opt.output.empty() && writer.isOpened()) {
            std::cerr << "  annotated video saved to " << opt.output << "\n";
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
