#pragma once

#include <cmath>
#include <vector>

#include "path/catmullRom.h"

/**
 * @brief Per-call parameters for pure pursuit path following.
 */
struct FollowPathParams {
  bool forwards = true;
  double maxSpeed = 80.0;
  double minSpeed = 0.0;
  double earlyExitRange = 0.0;
  double slewRate = 800.0;
  double lookahead = 15.0;
};

/**
 * @brief Output of one pure pursuit update.
 */
struct PurePursuitOutput {
  double leftSpeed = 0;
  double rightSpeed = 0;
  size_t closestIdx = 0;
  double targetVel = 0;
  double curvature = 0;
  Pose goalPoint;
};

/**
 * @brief Pure pursuit controller for a differential-drive robot.
 *
 * Computes desired wheel speeds from current pose and path.
 * The FollowPath command applies these to the Drivetrain subsystem.
 */
class PurePursuitController {
 public:
  explicit PurePursuitController(double track_width);

  PurePursuitOutput calculate(const Pose& current, const CatmullRomPath& path,
                              const FollowPathParams& params) const;

  void setTrackWidth(double tw);
  double getTrackWidth() const;

 private:
  double m_track_width;

  size_t findClosest(const Pose& current, const CatmullRomPath& path) const;

  Pose findLookahead(const Pose& current, const CatmullRomPath& path,
                     double lookahead_dist, size_t closestIdx) const;

  double computeCurvature(const Pose& current, const Pose& lookahead,
                          double lookahead_dist) const;

  static void toWheelSpeeds(double curvature, double velocity,
                            double trackwidth, double& left_out,
                            double& right_out);
};
