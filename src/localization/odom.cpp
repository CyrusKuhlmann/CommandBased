#include "localization/odom.h"

#include <cmath>

#include "Eigen/Dense"

void Odom::update_raw_values() {
  prev_theta_degrees = theta_degrees;
  theta_degrees =
      imu.get_rotation() * CONFIG::IMU_CORRECTION_FACTOR + theta_offset;
  average_theta_degrees = (theta_degrees + prev_theta_degrees) / 2.0;
  delta_theta_degrees = theta_degrees - prev_theta_degrees;

  // Average all drivetrain motor encoder positions and apply external gear
  // ratio
  auto left_positions = leftMotors.get_position_all();
  auto right_positions = rightMotors.get_position_all();
  double sum = 0.0;
  int count = 0;
  for (auto pos : left_positions) {
    sum += pos;
    count++;
  }
  for (auto pos : right_positions) {
    sum += pos;
    count++;
  }
  double avg_motor_centidegrees =
      (sum / count) * 100.0;  // get_position returns degrees
  int forward_centidegrees = static_cast<int>(
      avg_motor_centidegrees * CONFIG::DRIVETRAIN_EXTERNAL_GEAR_RATIO);
  int lateral_centidegrees = -lateral_rot.get_position();

  forward_pod.update(forward_centidegrees, deg_to_rad(delta_theta_degrees));
  lateral_pod.update(lateral_centidegrees, deg_to_rad(delta_theta_degrees));
}

void Odom::update_xy() {
  prev_xy = xy;
  Eigen::Matrix<double, 2, 1> delta_xy;
  delta_xy << lateral_pod.get_corrected_delta_inches(),
      forward_pod.get_corrected_delta_inches();

  double average_theta_radians = deg_to_rad(-average_theta_degrees);
  Eigen::Matrix<double, 2, 2> R;
  R << cos(average_theta_radians), -sin(average_theta_radians),
      sin(average_theta_radians), cos(average_theta_radians);

  xy = prev_xy + R * delta_xy;
}

void Odom::update() {
  update_raw_values();
  update_xy();
}

Eigen::Matrix<double, 2, 1> Odom::get_xy_inches() { return xy; }

double Odom::get_theta_degrees() { return theta_degrees; }

void Odom::manual_set_xy_theta(double x_inches, double y_inches,
                               double theta_deg) {
  xy(0, 0) = x_inches;
  xy(1, 0) = y_inches;
  prev_xy = xy;  // sync prev_xy to prevent a delta spike
  theta_offset = theta_deg - imu.get_rotation() * CONFIG::IMU_CORRECTION_FACTOR;
  theta_degrees = theta_deg;
  prev_theta_degrees = theta_deg;
  delta_theta_degrees = 0.0;
  average_theta_degrees = theta_deg;
}

void Odom::reset(double x_inches, double y_inches, double theta_deg) {
  // Reset pods so they don't compute a huge delta after sensor tare
  forward_pod.reset();
  lateral_pod.reset();

  // Reset all odom state
  delta_theta_degrees = 0.0;
  average_theta_degrees = theta_deg;
  manual_set_xy_theta(x_inches, y_inches, theta_deg);
}

double Odom::angle_to_heading_impl(double target_degrees,
                                   double current_theta) const {
  double current_degrees = std::fmod(current_theta + 180.0, 360.0);
  if (current_degrees < 0) current_degrees += 360.0;
  current_degrees -= 180.0;

  double raw_difference = target_degrees - current_degrees;
  if (raw_difference > 180.0)
    return raw_difference - 360.0;
  else if (raw_difference <= -180.0)
    return raw_difference + 360.0;
  return raw_difference;
}

double Odom::angle_to_heading_degrees(double target_degrees) {
  return angle_to_heading_impl(target_degrees, theta_degrees);
}

double Odom::distance_to_point_inches(Eigen::Matrix<double, 2, 1> target_xy) {
  return (target_xy - xy).norm();
}

double Odom::angle_to_point_degrees(Eigen::Matrix<double, 2, 1> target_xy) {
  Eigen::Matrix<double, 2, 1> delta_xy = target_xy - xy;
  double target_degrees =
      90.0 - rad_to_deg(atan2(delta_xy(1, 0), delta_xy(0, 0)));
  return angle_to_heading_impl(target_degrees, theta_degrees);
}
