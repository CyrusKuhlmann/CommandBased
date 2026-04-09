#pragma once

#include <cmath>

#include "command/command.h"
#include "config.h"
#include "controllers/pid.h"
#include "subsystems/drivetrain.h"

/**
 * @brief Parameters for MoveToPose.
 */
struct MoveToPoseParams {
  bool forwards = true;
  float lead = 0.6f;
  float maxSpeed = 100;
  float minSpeed = 0;
  float earlyExitRange = 0;
};

/**
 * @brief Command that drives the robot to a target pose using a boomerang
 *        controller, then optionally corrects heading at the end.
 *
 * Uses a carrot point placed along the target heading vector. The distance
 * between the carrot and the robot determines the lateral PID error while
 * the heading to the carrot drives the angular PID.
 *
 * Replaces Actor::moveToPose() blocking call.
 */
class MoveToPose : public Command {
 public:
  MoveToPose(Drivetrain* drivetrain, float x, float y, float theta,
             MoveToPoseParams params = {}, int timeout_ms = 5000);

  void initialize() override;
  void execute() override;
  bool isFinished() override;
  void end(bool interrupted) override;
  std::vector<Subsystem*> getRequirements() override;

 private:
  enum class Phase { BOOMERANG, FINAL_TURN };

  Drivetrain* m_drivetrain;
  float m_targetX, m_targetY, m_targetTheta;
  MoveToPoseParams m_params;
  int m_timeout;

  Phase m_phase = Phase::BOOMERANG;

  PID m_lateralPID;
  PID m_angularPID;
  ExitCondition m_smallExit;
  ExitCondition m_largeExit;

  // Final turn PIDs
  PID m_finalTurnPID;
  ExitCondition m_finalTurnSmallExit;
  ExitCondition m_finalTurnLargeExit;
  float m_prevFinalTurnOutput = 0;

  float m_prevLateralOutput = 0;
  float m_prevAngularOutput = 0;
  int m_startTime = 0;
  int m_finalTurnStartTime = 0;

  void beginFinalTurn();

  static float angleError(float target, float current);
  static float slew(float target, float current, float maxChange);

  template <typename T>
  static T clampValue(T val, T lo, T hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
  }
};
