#include "localization/pfLocalization.h"

#include <cmath>

PFLocalization::PFLocalization(Odom& odom_ref)
    : odom(odom_ref),
      left_distance(CONFIG::LEFT_DISTANCE_PORT),
      right_distance(CONFIG::RIGHT_DISTANCE_PORT),
      pf(CONFIG::PF_NUM_PARTICLES) {}

void PFLocalization::initialize(float start_x, float start_y, float spread) {
  pf.initialize(start_x, start_y, spread);
  prev_odom_xy = odom.get_xy_inches();
  distance_since_update = 0.0f;
  heading_at_last_update = static_cast<float>(odom.get_theta_degrees());
  last_sensor_update_ms = pros::millis();
  cached_estimate = pf.estimate();
  initialized = true;
}

void PFLocalization::update() {
  if (!initialized) return;

  Eigen::Matrix<double, 2, 1> current_xy = odom.get_xy_inches();
  Eigen::Matrix<double, 2, 1> delta = current_xy - prev_odom_xy;
  prev_odom_xy = current_xy;

  // Motion update is cheap — runs every scheduler tick.
  pf.update_motion(static_cast<float>(delta(0)), static_cast<float>(delta(1)));

  // Track accumulated displacement since last sensor update.
  float displacement = static_cast<float>(delta.norm());
  distance_since_update += displacement;

  // Throttle: only run the expensive sensor update + resample when the
  // robot has moved enough OR enough wall-clock time has elapsed (Echo pattern).
  uint32_t now = pros::millis();
  bool enough_distance =
      distance_since_update >= CONFIG::PF_MIN_DISTANCE_UPDATE;
  bool enough_time =
      (now - last_sensor_update_ms) >= CONFIG::PF_MAX_UPDATE_INTERVAL_MS;
  float current_heading = static_cast<float>(odom.get_theta_degrees());
  float heading_delta = std::abs(current_heading - heading_at_last_update);
  if (heading_delta > 180.0f) heading_delta = 360.0f - heading_delta;
  bool enough_rotation =
      heading_delta >= CONFIG::PF_MIN_HEADING_CHANGE_DEG;

  if (!enough_distance && !enough_time && !enough_rotation) {
    cached_estimate = pf.estimate();
    return;
  }

  float left_inches = static_cast<float>(left_distance.get_distance_inches());
  float right_inches = static_cast<float>(right_distance.get_distance_inches());
  float heading_rad =
      static_cast<float>(odom.get_theta_degrees() * M_PI / 180.0);

  bool did_update = false;
  if (left_inches < right_inches && left_distance.is_valid_reading()) {
    pf.update_sensor(left_inches, right_inches, heading_rad);
    pf.resample();
    did_update = true;
  } else if (right_inches < left_inches && right_distance.is_valid_reading()) {
    pf.update_sensor(left_inches, right_inches, heading_rad);
    pf.resample();
    did_update = true;
  }

  if (did_update) {
    distance_since_update = 0.0f;
    heading_at_last_update = current_heading;
    last_sensor_update_ms = now;
  }

  cached_estimate = pf.estimate();
}

Eigen::Vector2f PFLocalization::get_estimate() const {
  return cached_estimate;
}

Eigen::Matrix<double, 2, 1> PFLocalization::get_xy_inches() {
  return Eigen::Matrix<double, 2, 1>(
      static_cast<double>(cached_estimate.x()),
      static_cast<double>(cached_estimate.y()));
}

double PFLocalization::get_theta_degrees() { return odom.get_theta_degrees(); }
