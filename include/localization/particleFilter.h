#pragma once

#include <algorithm>
#include <random>
#include <vector>

#include "Eigen/Dense"

struct Particle {
  Eigen::Vector2f state;
  float weight;
  bool is_sensor_updated;
};

/**
 * @brief Particle filter for 2-D localization on a VEX field.
 *
 * Uses distance sensors to re-weight particles and systematic resampling
 * to maintain a position estimate.
 */
class ParticleFilter {
 public:
  Eigen::Vector2f right_sensor_offset = Eigen::Vector2f(7.0f, 0.0f);
  Eigen::Vector2f left_sensor_offset = Eigen::Vector2f(-7.0f, 0.0f);
  float sigma_motion = 0.15f;
  float sigma_sensor = 1.0f;
  static constexpr float FIELD_WIDTH = 144.0f;
  static constexpr float FIELD_HEIGHT = 144.0f;
  static constexpr float FIELD_HALF_W = FIELD_WIDTH / 2.0f;
  static constexpr float FIELD_HALF_H = FIELD_HEIGHT / 2.0f;

  explicit ParticleFilter(int num_particles);

  void initialize();
  void initialize(float center_x, float center_y, float spread);

  void update_sensor(float left_dist_inches, float right_dist_inches,
                     float heading_rad);
  void update_motion(float delta_x, float delta_y);
  void resample();
  Eigen::Vector2f estimate() const;

  const std::vector<Particle>& get_particles() const { return particles; }

 private:
  int N;
  std::vector<Particle> particles;
  std::vector<Particle> old_particles;  // reuse buffer for resampling
  Eigen::Vector2f cached_estimate = Eigen::Vector2f::Zero();
  std::ranlux24_base generator;

  static float cheap_norm_pdf(float x);
  float compute_likelihood(float predicted, float actual);
  void update_particle(Particle& particle, float left_dist_inches,
                       float right_dist_inches, float heading_rad);
  float raycast(const Eigen::Vector2f& position, float angle_rad);
  static bool out_of_field(const Eigen::Vector2f& pos);
  void recompute_estimate();
};
