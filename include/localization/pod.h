#pragma once

/**
 * @brief Tracking wheel pod for odometry.
 *
 * Tracks raw wheel position and applies directional correction factors
 * to compensate for mechanical imperfections.
 */
class OdomPod {
 private:
  double wheel_diameter_inches;
  double correction_clock;
  double correction_counterclock;
  double prev_raw_inches = 0.0;
  double raw_inches = 0.0;
  double prev_correction_inches = 0.0;
  double correction_inches = 0.0;

 public:
  OdomPod(double wheel_diameter, double corr_clock, double corr_counterclock)
      : wheel_diameter_inches(wheel_diameter),
        correction_clock(corr_clock),
        correction_counterclock(corr_counterclock) {}

  double get_corrected_inches();
  double get_raw_inches();
  double get_corrected_delta_inches();
  double get_raw_delta_inches();
  double get_correction_delta_inches();

  /**
   * @brief Reset all accumulated pod state to zero.
   * Must be called whenever sensors are tared to keep pod in sync.
   */
  void reset() {
    prev_raw_inches = 0.0;
    raw_inches = 0.0;
    prev_correction_inches = 0.0;
    correction_inches = 0.0;
  }

  /**
   * @brief Update pod state from a sensor reading.
   * @param sensor_centidegrees Raw rotation sensor value in centidegrees
   * @param delta_theta_radians Change in robot heading since last update
   */
  void update(int sensor_centidegrees, double delta_theta_radians);
};
