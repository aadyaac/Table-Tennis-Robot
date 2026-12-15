#pragma once

#include "types.hpp"

#include <cstddef>

class RoutineManager {
public:
    // How far adaptive mode nudges a shot toward the predicted ball position:
    // degrees per normalized unit (a ball at the right edge, x = +1, adds
    // kPanDegPerUnit of pan). These match the old per-pixel gains on a
    // 640x480 camera and still need tuning on the real robot.
    static constexpr double kPanDegPerUnit = 12.8;
    static constexpr double kTiltDegPerUnit = 7.2;
    static constexpr double kPwmPerUnitSpeed = 0.048;

    TrainingRoutine defaultRoutine() const;

    // Command for the shot_index-th shot of the routine. Shots are taken in
    // the order they are listed and the routine repeats from the start once
    // it reaches the end (shot_index 0, 1, 2, ... -> sequence[0], [1], [2], ...).
    ShotCommand computeReturnCommand(const TrainingRoutine& routine,
                                     const TrajectoryState& state,
                                     std::size_t shot_index) const;
};
