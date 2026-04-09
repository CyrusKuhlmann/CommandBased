#pragma once

#include <cmath>

#include "command/command.h"
#include "config.h"
#include "controllers/pid.h"
#include "subsystems/drivetrain.h"

/**
 * @brief Parameters for TurnToHeading.
 */
struct TurnToHeadingParams {
  float maxSpeed = 100;
  float minSpeed = 0;
  float earlyExitRange = 0;
};

/**
 * @brief Command that turns the robot to an absolute heading using PID.
 *
 * Replaces Actor::turnToHeading() blocking call.
 */
class TurnToHeading : public Command {
 public:
  TurnToHeading(Drivetrain* drivetrain, float target_degrees,
                TurnToHeadingParams params = {}, int timeout_ms = 5000);

  void initialize() override;
  void execute() override;
  bool isFinished() override;
  void end(bool interrupted) override;
  std::vector<Subsystem*> getRequirements() override;

 private:
  Drivetrain* m_drivetrain;
  float m_target;
  TurnToHeadingParams m_params;
  int m_timeout;

  PID m_angularPID;
  ExitCondition m_smallExit;
  ExitCondition m_largeExit;

  float m_prevOutput = 0;
  float m_startHeading = 0;
  int m_startTime = 0;

  static float angleError(float target, float current);
  static float slew(float target, float current, float maxChange);

  template <typename T>
  static T clampValue(T val, T lo, T hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
  }
};
