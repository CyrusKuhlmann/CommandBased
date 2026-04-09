#pragma once

#include "command/command.h"
#include "subsystems/drivetrain.h"

/**
 * @brief Command that drives at a constant speed for a fixed duration.
 *
 * Maintains initial heading using proportional correction.
 * Replaces Actor::driveTime() blocking call.
 */
class DriveTime : public Command {
 public:
  DriveTime(Drivetrain* drivetrain, float time_ms, float speed_percent);

  void initialize() override;
  void execute() override;
  bool isFinished() override;
  void end(bool interrupted) override;
  std::vector<Subsystem*> getRequirements() override;

 private:
  Drivetrain* m_drivetrain;
  float m_duration;
  float m_speed;

  float m_startHeading = 0;
  int m_startTime = 0;

  static constexpr float KP_HEADING = 0.85f;

  static float angleError(float target, float current);

  template <typename T>
  static T clampValue(T val, T lo, T hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
  }
};
