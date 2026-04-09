#pragma once

#include <cmath>

#include "command/command.h"
#include "config.h"
#include "controllers/pid.h"
#include "subsystems/drivetrain.h"

/**
 * @brief Parameters for DriveStraight.
 */
struct DriveStraightParams {
  bool forwards = true;
  float maxSpeed = 100;
  float minSpeed = 0;
  float earlyExitRange = 0;
};

/**
 * @brief Command that drives the robot forward/backward a distance in inches.
 *
 * Uses lateral PID for distance and angular PID for heading correction.
 * Replaces Actor::driveStraight() blocking call.
 */
class DriveStraight : public Command {
 public:
  DriveStraight(Drivetrain* drivetrain, float distance_inches,
                DriveStraightParams params = {}, int timeout_ms = 5000);

  void initialize() override;
  void execute() override;
  bool isFinished() override;
  void end(bool interrupted) override;
  std::vector<Subsystem*> getRequirements() override;

 private:
  Drivetrain* m_drivetrain;
  float m_distance;
  DriveStraightParams m_params;
  int m_timeout;

  PID m_lateralPID;
  PID m_angularPID;
  ExitCondition m_smallExit;
  ExitCondition m_largeExit;

  float m_prevLateralOutput = 0;
  float m_prevAngularOutput = 0;
  Eigen::Vector2d m_startXY;
  float m_startHeading = 0;
  int m_startTime = 0;
  float m_distanceTraveled = 0;

  static float angleError(float target, float current);
  static float slew(float target, float current, float maxChange);

  template <typename T>
  static T clampValue(T val, T lo, T hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
  }
};
