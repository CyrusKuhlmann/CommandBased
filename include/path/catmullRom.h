#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

#include "Eigen/Dense"

/**
 * @brief 2-D position + heading.
 */
struct Pose {
  double x = 0;
  double y = 0;
  double theta = 0;  // degrees, CW-positive from +y

  Pose() = default;
  Pose(double x, double y, double theta = 0) : x(x), y(y), theta(theta) {}

  Eigen::Vector2d vec() const { return {x, y}; }
  double thetaRad() const { return theta * M_PI / 180.0; }

  double distanceTo(const Pose& other) const {
    double dx = other.x - x;
    double dy = other.y - y;
    return std::sqrt(dx * dx + dy * dy);
  }

  static double normaliseDeg(double deg) {
    deg = std::fmod(deg, 360.0);
    if (deg < 0) deg += 360.0;
    return deg;
  }
};

/**
 * @brief A single cached sample on a geometric path.
 */
struct PathPoint {
  Pose pose;
  double curvature = 0;
  double d_curvature = 0;
  double arc_length = 0;
};

/**
 * @brief Catmull-Rom spline path through a set of waypoints.
 *
 * Pure geometry — no robot physics. Used by FollowPath command via
 * the PurePursuitController.
 */
class CatmullRomPath {
 public:
  CatmullRomPath(const std::vector<Pose>& waypoints, double alpha = 0.5,
                 int samples_per_segment = 100);

  double totalLength() const;
  double originalLength() const;
  size_t size() const;
  const PathPoint& operator[](size_t i) const;
  const std::vector<PathPoint>& points() const;
  const std::vector<Pose>& waypoints() const;

  PathPoint sampleAtArcLength(double s) const;
  size_t closestPointIndex(double x, double y) const;
  PathPoint closestPoint(double x, double y) const;

  static double headingBetween(const PathPoint& a, const PathPoint& b);

  void extend(double distance);

 private:
  std::vector<Pose> m_waypoints;
  std::vector<PathPoint> m_points;
  double m_alpha;
  int m_samples_per_segment;
  double m_original_length = -1.0;

  void buildSpline();

  static Eigen::Vector2d evalHermite(const Eigen::Vector2d& p0,
                                     const Eigen::Vector2d& p1,
                                     const Eigen::Vector2d& m0,
                                     const Eigen::Vector2d& m1, double t);
  static Eigen::Vector2d evalHermiteDeriv(const Eigen::Vector2d& p0,
                                          const Eigen::Vector2d& p1,
                                          const Eigen::Vector2d& m0,
                                          const Eigen::Vector2d& m1, double t);
  static Eigen::Vector2d evalHermiteDeriv2(const Eigen::Vector2d& p0,
                                           const Eigen::Vector2d& p1,
                                           const Eigen::Vector2d& m0,
                                           const Eigen::Vector2d& m1, double t);
  static double computeCurvature(const Eigen::Vector2d& d1,
                                 const Eigen::Vector2d& d2);
};
