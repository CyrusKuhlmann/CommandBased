#pragma once

#include <cmath>

#include "command/command.h"
#include "config.h"
#include "controllers/pid.h"
#include "subsystems/drivetrain.h"

/**
 * @brief Parameters for MoveToPoint.
 */
struct MoveToPointParams {
  bool forwards = true;
  float maxSpeed = 100;
  float minSpeed = 0;
  float earlyExitRange = 0;
  float turnMaxSpeed = 0;  // 0 = use maxSpeed for turning too
};

/**
 * @brief Command that turns toward a point then drives to it (two phases).
 *
 * Phase 1 (TURNING): PID turn to face the target point.
 * Phase 2 (DRIVING): PID drive straight to the target.
 *
 * Replaces Actor::moveToPoint() blocking call.
 */
class MoveToPoint : public Command {
 public:
  MoveToPoint(Drivetrain* drivetrain, float x, float y,
              MoveToPointParams params = {}, int turnTimeout_ms = 2000,
              int driveTimeout_ms = 3000);

  void initialize() override;
  void execute() override;
  bool isFinished() override;
  void end(bool interrupted) override;
  std::vector<Subsystem*> getRequirements() override;

 private:
  enum class Phase { TURNING, DRIVING };

  Drivetrain* m_drivetrain;
  float m_targetX, m_targetY;
  MoveToPointParams m_params;
  int m_turnTimeoutParam;
  int m_driveTimeoutParam;

  Phase m_phase = Phase::TURNING;
  float m_targetHeading = 0;

  // PIDs for turning phase
  PID m_turnPID;
  ExitCondition m_turnSmallExit;
  ExitCondition m_turnLargeExit;
  float m_prevTurnOutput = 0;
  float m_effectiveTurnMaxSpeed = 100;

  // PIDs for driving phase
  PID m_lateralPID;
  PID m_headingPID;
  ExitCondition m_driveSmallExit;
  ExitCondition m_driveLargeExit;
  float m_prevLateralOutput = 0;
  float m_prevHeadingOutput = 0;
  Eigen::Vector2d m_driveStartXY;
  float m_driveDistance = 0;
  float m_driveHeading = 0;

  int m_startTime = 0;
  int m_turnTimeout = 0;
  int m_driveTimeout = 0;
  int m_turnStartTime = 0;
  int m_driveStartTime = 0;

  void beginDrivingPhase();

  static float angleError(float target, float current);
  static float slew(float target, float current, float maxChange);

  template <typename T>
  static T clampValue(T val, T lo, T hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
  }
};
