#pragma once

#include "api.h"

/**
 * @brief Wrapper for the V5 Distance Sensor with inch conversion.
 */
class DistanceSensor {
 private:
  pros::Distance sensor;

 public:
  explicit DistanceSensor(int port);

  double get_distance_inches();
  int get_distance_mm();
  int get_confidence();
  bool is_valid_reading();
};
