#include "commands/drive/followPath.h"

#include <cmath>

FollowPath::FollowPath(Drivetrain* drivetrain, const CatmullRomPath& path,
                       const PurePursuitController& pursuit,
                       const FollowPathParams& params, double settle_dist,
                       int timeout_ms)
    : m_drivetrain(drivetrain),
      m_path(path),
      m_pursuit(pursuit),
      m_params(params),
      m_settleDist(settle_dist),
      m_timeout(timeout_ms) {}

std::vector<Subsystem*> FollowPath::getRequirements() { return {m_drivetrain}; }

void FollowPath::initialize() {
  m_prevLeft = 0;
  m_prevRight = 0;
  m_done = false;
  m_startTime = pros::millis();

  // Auto-compute timeout if not provided
  if (m_timeout <= 0) {
    double speed_pct = std::abs(m_params.maxSpeed);
    double approx_vel = (speed_pct / 100.0) * 34.0;  // ~34 in/s at 100%
    if (approx_vel < 1.0) approx_vel = 1.0;
    m_computedTimeout =
        static_cast<int>(m_path.totalLength() / approx_vel * 1000.0) + 2000;
  } else {
    m_computedTimeout = m_timeout;
  }
}

void FollowPath::execute() {
  const double dt = 0.01;  // 10ms scheduler tick

  Pose current = m_drivetrain->getPose();
  PurePursuitOutput cmd = m_pursuit.calculate(current, m_path, m_params);

  double left_pct = cmd.leftSpeed;
  double right_pct = cmd.rightSpeed;

  // Slew rate limiting
  if (m_params.slewRate > 0) {
    double maxChange = m_params.slewRate * dt;
    double dl = left_pct - m_prevLeft;
    double dr = right_pct - m_prevRight;
    if (std::abs(dl) > maxChange)
      left_pct = m_prevLeft + (dl > 0 ? maxChange : -maxChange);
    if (std::abs(dr) > maxChange)
      right_pct = m_prevRight + (dr > 0 ? maxChange : -maxChange);
  }
  m_prevLeft = left_pct;
  m_prevRight = right_pct;

  m_drivetrain->setPct(left_pct, right_pct);

  // Check exit conditions
  const Pose& finalPose = m_path[m_path.size() - 1].pose;
  double dx = finalPose.x - current.x;
  double dy = finalPose.y - current.y;
  double dist_to_end = std::sqrt(dx * dx + dy * dy);

  if (cmd.closestIdx >= m_path.size() - 1) {
    m_done = true;
  } else if (m_params.earlyExitRange > 0 &&
             dist_to_end < m_params.earlyExitRange) {
    m_done = true;
  } else if (dist_to_end < m_settleDist) {
    m_done = true;
  }
}

bool FollowPath::isFinished() {
  if (m_done) return true;
  int elapsed = pros::millis() - m_startTime;
  if (elapsed > m_computedTimeout) return true;
  return false;
}

void FollowPath::end(bool interrupted) {
  if (m_params.minSpeed == 0.0) {
    m_drivetrain->stop();
  }
}
