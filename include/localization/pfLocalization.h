#pragma once

#include <atomic>

#include "Eigen/Dense"
#include "api.h"
#include "config.h"
#include "localization/distanceSensor.h"
#include "localization/iRobotState.h"
#include "localization/odom.h"
#include "localization/particleFilter.h"

/**
 * @brief Fuses particle filter position with odometry heading.
 *
 * In the command architecture, update() is called from Drivetrain::periodic()
 * instead of running in a separate task.
 */
class PFLocalization : public IRobotState {
 private:
  Odom& odom;
  DistanceSensor left_distance;
  DistanceSensor right_distance;
  ParticleFilter pf;
  std::atomic<bool> initialized{false};
  Eigen::Matrix<double, 2, 1> prev_odom_xy =
      Eigen::Matrix<double, 2, 1>::Zero();

 public:
  PFLocalization(Odom& odom_ref);

  void initialize(float start_x, float start_y,
                  float spread = CONFIG::PF_INITIAL_SPREAD);

  /**
   * @brief Run one particle filter update cycle.
   * Called from Drivetrain::periodic().
   */
  void update();

  Eigen::Vector2f get_estimate() const;

  // IRobotState interface
  Eigen::Matrix<double, 2, 1> get_xy_inches() override;
  double get_theta_degrees() override;
};
