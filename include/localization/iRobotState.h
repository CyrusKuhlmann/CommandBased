#pragma once

#include "Eigen/Dense"

/**
 * @brief Interface for objects that can provide robot position and heading.
 *
 * Implemented by Odom (raw odometry) and PFLocalization (fused estimate).
 */
class IRobotState {
 public:
  virtual ~IRobotState() = default;
  virtual Eigen::Matrix<double, 2, 1> get_xy_inches() = 0;
  virtual double get_theta_degrees() = 0;
};
