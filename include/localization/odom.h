#pragma once

#include <cmath>

#include "Eigen/Dense"
#include "api.h"
#include "config.h"
#include "localization/iRobotState.h"
#include "localization/pod.h"

/**
 * @brief Custom odometry system using tracking wheels + IMU.
 *
 * In the command architecture this is owned by the Drivetrain subsystem
 * and updated inside Drivetrain::periodic() rather than in a separate task.
 */
class Odom : public IRobotState {
 private:
  OdomPod forward_pod;
  OdomPod lateral_pod;
  pros::Imu& imu;
  pros::MotorGroup& leftMotors;
  pros::MotorGroup& rightMotors;
  pros::Rotation& lateral_rot;

  double delta_theta_degrees = 0.0;
  double theta_degrees = 0.0;
  double prev_theta_degrees = 0.0;
  double average_theta_degrees = 0.0;
  double theta_offset = 0.0;

  Eigen::Matrix<double, 2, 1> xy = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 2, 1> prev_xy = Eigen::Matrix<double, 2, 1>::Zero();

  static double rad_to_deg(double rad) { return rad * (180.0 / M_PI); }
  static double deg_to_rad(double deg) { return deg * (M_PI / 180.0); }

  void update_raw_values();
  void update_xy();

 public:
  Odom(pros::Imu& imu_ref, pros::MotorGroup& left_motors,
       pros::MotorGroup& right_motors, pros::Rotation& lat_rot)
      : forward_pod(CONFIG::DRIVETRAIN_WHEEL_DIAMETER, 0.0, 0.0),
        lateral_pod(CONFIG::TRACKING_WHEEL_DIAMETER,
                    CONFIG::LATERAL_CORRECTION_CLOCK,
                    CONFIG::LATERAL_CORRECTION_COUNTERCLOCK),
        imu(imu_ref),
        leftMotors(left_motors),
        rightMotors(right_motors),
        lateral_rot(lat_rot) {}

  /**
   * @brief Run one odometry update cycle.
   * Called from Drivetrain::periodic() every scheduler tick.
   */
  void update();

  // IRobotState interface
  Eigen::Matrix<double, 2, 1> get_xy_inches() override;
  double get_theta_degrees() override;

  double distance_to_point_inches(Eigen::Matrix<double, 2, 1> target_xy);
  double angle_to_point_degrees(Eigen::Matrix<double, 2, 1> target_xy);
  double angle_to_heading_degrees(double target_degrees);

  void manual_set_xy_theta(double x_inches, double y_inches, double theta_deg);

  /**
   * @brief Full reset of all odometry state.
   * Call after sensor tare + before setting a new start pose.
   */
  void reset(double x_inches, double y_inches, double theta_deg);

 private:
  double angle_to_heading_impl(double target_degrees,
                               double current_theta) const;
};
