#include "localization/pod.h"

#include <cmath>

void OdomPod::update(int sensor_centidegrees, double delta_theta_radians) {
  prev_raw_inches = raw_inches;
  prev_correction_inches = correction_inches;

  // Convert centidegrees to inches
  double circumference = wheel_diameter_inches * M_PI;
  raw_inches = (sensor_centidegrees / 36000.0) * circumference;

  // Apply directional correction
  if (delta_theta_radians > 0) {
    correction_inches += correction_clock * delta_theta_radians;
  } else {
    correction_inches += correction_counterclock * delta_theta_radians;
  }
}

double OdomPod::get_corrected_inches() {
  return raw_inches + correction_inches;
}

double OdomPod::get_raw_inches() { return raw_inches; }

double OdomPod::get_corrected_delta_inches() {
  return get_raw_delta_inches() + get_correction_delta_inches();
}

double OdomPod::get_raw_delta_inches() { return raw_inches - prev_raw_inches; }

double OdomPod::get_correction_delta_inches() {
  return correction_inches - prev_correction_inches;
}
