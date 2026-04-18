#pragma once

#include "controllers/pid.h"
#include "units/units.hpp"

/**
 * @brief Centralized configuration constants for the robot.
 *
 * All tuning values, port assignments, and physical dimensions live here
 * so they can be adjusted in one place.
 */
namespace CONFIG {

// ═══════════════════════════════════════════════════════════════════
//  Motor Ports
// ═══════════════════════════════════════════════════════════════════
constexpr int LEFT_MOTOR_1 = -1;
constexpr int LEFT_MOTOR_2 = -2;
constexpr int LEFT_MOTOR_3 = -4;
constexpr int RIGHT_MOTOR_1 = 11;
constexpr int RIGHT_MOTOR_2 = 12;
constexpr int RIGHT_MOTOR_3 = 13;

constexpr int BOTTOM_ROLLER_PORT = -17;
constexpr int MIDDLE_ROLLER_PORT = -3;
constexpr int TOP_ROLLER_PORT = 20;

// ═══════════════════════════════════════════════════════════════════
//  Sensor Ports
// ═══════════════════════════════════════════════════════════════════
constexpr int IMU_PORT = 16;
constexpr int LATERAL_ROTATION_PORT = 6;
constexpr int LEFT_DISTANCE_PORT = 7;
constexpr int RIGHT_DISTANCE_PORT = 15;

// ═══════════════════════════════════════════════════════════════════
//  Pneumatic Ports (ADI)
// ═══════════════════════════════════════════════════════════════════
constexpr char MATCH_LOAD_LEFT_PORT = 'A';
constexpr char MATCH_LOAD_RIGHT_PORT = 'H';
constexpr char WING_PORT = 'B';
constexpr char HOOD_PORT = 'G';

// ═══════════════════════════════════════════════════════════════════
//  Physical Dimensions
// ═══════════════════════════════════════════════════════════════════
constexpr double TRACK_WIDTH = 11.67;  // inches between wheel centers
constexpr double TRACKING_WHEEL_DIAMETER = 1.9965;              // inches
constexpr double DRIVETRAIN_WHEEL_DIAMETER = 4.13;              // inches
constexpr double DRIVETRAIN_EXTERNAL_GEAR_RATIO = 36.0 / 48.0;  // motor:wheel

// ═══════════════════════════════════════════════════════════════════
//  Odometry Correction Factors
// ═══════════════════════════════════════════════════════════════════
// constexpr double FORWARD_CORRECTION_CLOCK = 0.122668;
// constexpr double FORWARD_CORRECTION_COUNTERCLOCK = 0.130898;
constexpr double LATERAL_CORRECTION_CLOCK = 1.10856;
constexpr double LATERAL_CORRECTION_COUNTERCLOCK = 1.3381;
constexpr double IMU_CORRECTION_FACTOR =
    1.0059 * (360.0 / 359.0) * (360.0 / 361.11393);

// ═══════════════════════════════════════════════════════════════════
//  Motion Controller Settings
// ═══════════════════════════════════════════════════════════════════
struct MotionControllerSettings {
  float kP;
  float kI;
  float kD;
  float windupRange;
  float smallError;
  float smallErrorTimeout;
  float largeError;
  float largeErrorTimeout;
  float slew;
};

inline constexpr MotionControllerSettings LATERAL_SETTINGS = {
    .kP = 7.8f,
    .kI = 0.005f,
    .kD = 2.0f,
    .windupRange = 3.0f,
    .smallError = 0.5f,
    .smallErrorTimeout = 50,
    .largeError = 1.25f,
    .largeErrorTimeout = 100,
    .slew = 0,
};

inline constexpr MotionControllerSettings ANGULAR_SETTINGS = {
    .kP = 2.91f,
    .kI = 0.0023f,
    .kD = 19.0f,
    .windupRange = 3.0f,
    .smallError = 0.5f,
    .smallErrorTimeout = 50,
    .largeError = 1.25f,
    .largeErrorTimeout = 100,
    .slew = 0,
};

// ═══════════════════════════════════════════════════════════════════
//  Localization Mode
// ═══════════════════════════════════════════════════════════════════
constexpr bool USE_PARTICLE_FILTER = true;

// ═══════════════════════════════════════════════════════════════════
//  Particle Filter
// ═══════════════════════════════════════════════════════════════════
constexpr int PF_NUM_PARTICLES = 600;
constexpr float PF_INITIAL_SPREAD = 5.0f;
constexpr float PF_MIN_DISTANCE_UPDATE = 2.0f;       // inches moved before sensor update
constexpr uint32_t PF_MAX_UPDATE_INTERVAL_MS = 1500;  // max ms between forced updates
constexpr float PF_MIN_HEADING_CHANGE_DEG = 10.0f;    // degrees rotated before forced sensor update

// ═══════════════════════════════════════════════════════════════════
//  Starting Position
// ═══════════════════════════════════════════════════════════════════
constexpr double START_X = 15.5;
constexpr double START_Y = -47.25;
constexpr double START_THETA = 90.0;

// ═══════════════════════════════════════════════════════════════════
//  Default Intake Speed
// ═══════════════════════════════════════════════════════════════════
constexpr int INTAKE_DEFAULT_SPEED = 127;

}  // namespace CONFIG
