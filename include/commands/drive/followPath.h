#pragma once

#include "command/command.h"
#include "path/catmullRom.h"
#include "path/purePursuit.h"
#include "subsystems/drivetrain.h"

/**
 * @brief Command that follows a CatmullRom path using pure pursuit.
 *
 * Applies slew rate limiting to motor outputs and exits when the robot
 * reaches the end of the path. Replaces Actor::followPath() blocking call.
 */
class FollowPath : public Command {
 public:
  FollowPath(Drivetrain* drivetrain, const CatmullRomPath& path,
             const PurePursuitController& pursuit,
             const FollowPathParams& params, double settle_dist = 1.5,
             int timeout_ms = 0);

  void initialize() override;
  void execute() override;
  bool isFinished() override;
  void end(bool interrupted) override;
  std::vector<Subsystem*> getRequirements() override;

 private:
  Drivetrain* m_drivetrain;
  CatmullRomPath m_path;
  const PurePursuitController& m_pursuit;
  FollowPathParams m_params;
  double m_settleDist;
  int m_timeout;

  double m_prevLeft = 0;
  double m_prevRight = 0;
  int m_startTime = 0;
  int m_computedTimeout = 0;
  bool m_done = false;
};
