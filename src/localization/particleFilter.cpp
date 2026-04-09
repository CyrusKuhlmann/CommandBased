#include "localization/particleFilter.h"

#include <algorithm>
#include <cmath>
#include <limits>

static constexpr float BODY_WIDTH = 18.0f;

ParticleFilter::ParticleFilter(int num_particles) : N(num_particles) {
  particles.resize(N);
}

void ParticleFilter::initialize() {
  std::uniform_real_distribution<float> dist_x(-FIELD_WIDTH / 2,
                                               FIELD_WIDTH / 2);
  std::uniform_real_distribution<float> dist_y(-FIELD_HEIGHT / 2,
                                               FIELD_HEIGHT / 2);
  for (auto& p : particles) {
    p.state = Eigen::Vector2f(dist_x(generator), dist_y(generator));
    p.weight = 1.0f / N;
    p.is_sensor_updated = false;
  }
}

void ParticleFilter::initialize(float center_x, float center_y, float spread) {
  std::normal_distribution<float> dist_x(center_x, spread);
  std::normal_distribution<float> dist_y(center_y, spread);
  for (auto& p : particles) {
    p.state = Eigen::Vector2f(
        std::clamp(dist_x(generator), -FIELD_WIDTH / 2, FIELD_WIDTH / 2),
        std::clamp(dist_y(generator), -FIELD_HEIGHT / 2, FIELD_HEIGHT / 2));
    p.weight = 1.0f / N;
    p.is_sensor_updated = false;
  }
}

float ParticleFilter::compute_likelihood(float predicted, float actual) {
  return std::exp(-0.5f * std::pow((predicted - actual) / sigma_sensor, 2));
}

void ParticleFilter::update_particle(Particle& particle, float left_dist_inches,
                                     float right_dist_inches,
                                     float heading_rad) {
  float right_angle = -heading_rad;
  float left_angle = static_cast<float>(M_PI) - heading_rad;

  Eigen::Rotation2Df rot(-heading_rad);
  Eigen::Vector2f right_offset_global = rot * right_sensor_offset;
  Eigen::Vector2f left_offset_global = rot * left_sensor_offset;

  float predicted_right =
      std::max(raycast(particle.state + right_offset_global, right_angle),
               BODY_WIDTH / 2 - std::abs(right_sensor_offset.x()));
  float predicted_left =
      std::max(raycast(particle.state + left_offset_global, left_angle),
               BODY_WIDTH / 2 - std::abs(left_sensor_offset.x()));

  if (predicted_right < predicted_left)
    particle.weight = compute_likelihood(predicted_right, right_dist_inches);
  else
    particle.weight = compute_likelihood(predicted_left, left_dist_inches);

  particle.is_sensor_updated = true;
}

void ParticleFilter::update_sensor(float left_dist_inches,
                                   float right_dist_inches, float heading_rad) {
  float heading_deg =
      std::fmod(heading_rad * 180.0f / static_cast<float>(M_PI), 360.0f);
  if (heading_deg < 0) heading_deg += 360.0f;

  bool use_up_down = (heading_deg >= 315.0f || heading_deg < 45.0f) ||
                     (heading_deg >= 135.0f && heading_deg < 225.0f);

  for (auto& p : particles) {
    if (use_up_down &&
        (std::abs(p.state.x()) > 48 ||
         (std::abs(p.state.x()) > 24 && std::abs(p.state.y()) > 24))) {
      update_particle(p, left_dist_inches, right_dist_inches, heading_rad);
    } else if (!use_up_down &&
               (std::abs(p.state.x()) < 36 && std::abs(p.state.y()) > 24)) {
      update_particle(p, left_dist_inches, right_dist_inches, heading_rad);
    }
  }
}

void ParticleFilter::update_motion(float delta_x, float delta_y) {
  float displacement = std::sqrt(delta_x * delta_x + delta_y * delta_y);
  float noise_sigma = sigma_motion * displacement;

  for (auto& p : particles) {
    float nx = 0.0f, ny = 0.0f;
    if (noise_sigma > 0.0f) {
      std::normal_distribution<float> noise(0.0f, noise_sigma);
      nx = noise(generator);
      ny = noise(generator);
    }
    p.state.x() += delta_x + nx;
    p.state.y() += delta_y + ny;
    p.state.x() = std::clamp(p.state.x(), -FIELD_WIDTH / 2, FIELD_WIDTH / 2);
    p.state.y() = std::clamp(p.state.y(), -FIELD_HEIGHT / 2, FIELD_HEIGHT / 2);
  }
}

void ParticleFilter::resample() {
  double sum_updated = 0.0;
  double sum_not_updated = 0.0;
  for (const auto& p : particles) {
    if (p.is_sensor_updated)
      sum_updated += p.weight;
    else
      sum_not_updated += p.weight;
  }
  if (sum_updated > 0.0) {
    for (auto& p : particles) {
      if (p.is_sensor_updated) {
        p.weight *= (1.0 - sum_not_updated) / sum_updated;
      }
    }
  }

  std::vector<Particle> new_particles(N);
  std::uniform_real_distribution<float> dist(0.0f, 1.0f / N);
  float r = dist(generator);
  float c = particles[0].weight;
  int i = 0;
  for (int m = 0; m < N; ++m) {
    float U = r + m * (1.0f / N);
    while (U > c && i < N - 1) {
      ++i;
      c += particles[i].weight;
    }
    new_particles[m] = particles[i];
    new_particles[m].weight = 1.0f / N;
    new_particles[m].is_sensor_updated = false;
  }
  particles = std::move(new_particles);
}

Eigen::Vector2f ParticleFilter::estimate_impl() const {
  Eigen::Vector2f mean = Eigen::Vector2f::Zero();
  float total_weight = 0.0f;
  for (const auto& p : particles) {
    mean += p.state * p.weight;
    total_weight += p.weight;
  }
  if (total_weight > 0) mean /= total_weight;
  return mean;
}

Eigen::Vector2f ParticleFilter::estimate() const { return estimate_impl(); }

float ParticleFilter::raycast(const Eigen::Vector2f& position,
                              float angle_rad) {
  float cos_a = std::cos(angle_rad);
  float sin_a = std::sin(angle_rad);
  float t = std::numeric_limits<float>::max();

  if (cos_a != 0) {
    float t1 = (-FIELD_WIDTH / 2 - position.x()) / cos_a;
    float t2 = (FIELD_WIDTH / 2 - position.x()) / cos_a;
    if (t1 > 0) t = std::min(t, t1);
    if (t2 > 0) t = std::min(t, t2);
  }
  if (sin_a != 0) {
    float t3 = (-FIELD_HEIGHT / 2 - position.y()) / sin_a;
    float t4 = (FIELD_HEIGHT / 2 - position.y()) / sin_a;
    if (t3 > 0) t = std::min(t, t3);
    if (t4 > 0) t = std::min(t, t4);
  }
  return t;
}
