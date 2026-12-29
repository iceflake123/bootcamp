#pragma once

#include "lemlib/api.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

namespace dbg {

struct Config {
    lemlib::Chassis* chassis = nullptr;

    // Optional: used on the Drive page.
    pros::MotorGroup* leftMotors = nullptr;
    pros::MotorGroup* rightMotors = nullptr;

    // Optional: used on the Diagnostics page.
    pros::Imu* imu = nullptr;
    pros::Rotation* verticalTracking = nullptr;
    pros::Rotation* horizontalTracking = nullptr;

    bool startOnPosePage = true;
};

// Starts the debug-screen task. Chassis must remain alive for the
// lifetime of the task, so pass a global/static Chassis.
void start(const Config& cfg);

// Stops the debug-screen task. It will exit after at most ~100 ms.
void stop();

} // namespace dbg