# Table Tennis Robot Control Software

C++/OpenCV software for a table-tennis training robot, built as a course project. It watches the table through a camera, detects the ball, predicts its path (including gravity and table bounces), picks the next shot from a training routine, and sends aiming and launch commands to an Arduino that drives pan/tilt servos and a launcher motor.

The robot hardware was never built, so the software can also run **without a robot**: point it at a webcam or a recorded video and it draws what it sees, predicts and would do.

<!-- Demo: add a GIF of the annotated video here, e.g. ![Demo](docs/demo.gif) -->

## Features
- **Ball detection** with OpenCV: colour threshold (orange or white ball) plus a roundness check, so table lines and other shapes are ignored.
- **Path prediction**: a least-squares fit through the ball's recent positions, a straight line sideways and a gravity curve vertically, with bounce prediction off the table.
- **Training routines**: a list of shots taken in order, one per ball, with an adaptive mode that adjusts aim toward the predicted ball position.
- **Arduino control** over serial with a simple text protocol (`config/protocol.md`), paced to the robot's shot timing.
- **Demo mode**: live window or saved video with the ball, trail, predicted path, bounce point and shots drawn on, plus a summary that measures prediction accuracy.
- **Unit tests** for detection, prediction and routine order.

## How it works
1. `VisionPipeline` finds the ball in each frame, as a position relative to the image centre (-1 to +1 on each axis).
2. `TrajectoryPredictor` fits a path through the last few positions and predicts where the ball will be 180 ms ahead, including a bounce if the table height is set.
3. `RoutineManager` picks the next shot in the routine and nudges it toward the predicted position.
4. `RobotController` sends the shot to the Arduino (`PAN=..;TILT=..;PWM=..;DWELL=..`) over serial at 115200 baud. `arduino/robot_controller.ino` turns that into servo angles and launcher speed.

## Install and build

**macOS** (needs [Homebrew](https://brew.sh)):
```bash
brew install cmake opencv
```

**Ubuntu / Debian, or Windows with WSL (Ubuntu):**
```bash
sudo apt install build-essential cmake libopencv-dev
```

Then, in the project folder:
```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Try it without a robot

**Live, with your webcam** (macOS or Linux):
```bash
./build/tt_robot --no-robot --show
```
A window opens with the camera feed and everything drawn on. Keys: `q` quit, `space` pause, `m` show the colour mask (white = "looks like the ball"; use it to check detection). On macOS, allow camera access for your terminal app the first time. Use `--camera 1` for an external webcam.

**On a recorded video** (works everywhere, including WSL, which can't use the webcam):
```bash
./build/tt_robot --video clip.mp4 --no-robot --show --output annotated.mp4
```
This plays the clip with the overlay, saves the annotated version to `annotated.mp4`, and prints each shot and a summary:

```
Summary
  frames: 308 (processed at 122 fps)
  ball detected in: 244 frames (79%)
  shots: 3
  prediction error, 180 ms ahead: median 12 px, mean 56 px (median 1% of frame width) over 202 checked predictions
```
(Those numbers are from a synthetic test clip, not real footage.) Prediction error compares each prediction with where the ball actually was 180 ms later.

### Filming a good clip
- **Use an orange ball** if you can. White works (`--ball white`), but white walls, shirts and table lines get in the way more.
- **Film from the side** of the table, phone held still (lean it on something), whole table in view.
- **Plain background** behind the table, and good, even light.
- **60 fps** if your phone offers it; normal speed, not slow-motion.
- A few short rallies or bounces with gaps in between, 10–30 seconds total.

### Bounce prediction
Tell it where the table surface is in the image, from -1 (top edge) to 1 (bottom edge): `--table-y 0.5` is halfway between the centre and the bottom. Run with `--show`, see where the white line lands, and adjust until it sits on the table.

### Making a GIF for this README
With [ffmpeg](https://ffmpeg.org) (`brew install ffmpeg` or `sudo apt install ffmpeg`):
```bash
ffmpeg -i annotated.mp4 -vf "fps=20,scale=720:-1" -loop 0 docs/demo.gif
```

## Running with the robot
Upload `arduino/robot_controller.ino` to an Arduino-compatible board wired to the pan servo (pin 5), tilt servo (pin 6) and launcher motor driver (pin 9). Plug the Arduino and camera into the computer running this program (a laptop or Raspberry Pi next to the table), then:
```bash
./build/tt_robot --port /dev/ttyUSB0 --show    # macOS ports look like /dev/cu.usbmodem*
```
It waits 2 s after connecting while the Arduino resets, sends nothing when no ball is in view, takes one shot per ball, and sends at most one command per `DWELL` period so commands don't pile up. `TT_SERIAL_PORT` and `TT_TABLE_Y` can be set instead of `--port` and `--table-y`. Run `./build/tt_robot --help` for all options.

### Docker
On a Linux computer connected to the robot and camera:
```bash
docker build -t tt-robot:latest .
docker run --rm -it --device=/dev/ttyUSB0 --device=/dev/video0 tt-robot:latest
```
or `docker compose up`. The camera and Arduino must be plugged into the machine running the container, so this can't run on a cloud server.
