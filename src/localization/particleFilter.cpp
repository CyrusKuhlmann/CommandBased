#include "localization/particleFilter.h"

#include <algorithm>
#include <cmath>
#include <limits>

static constexpr float BODY_WIDTH = 18.0f;

ParticleFilter::ParticleFilter(int num_particles) : N(num_particles) {
  particles.resize(N);
  old_particles.resize(N);
}

void ParticleFilter::initialize() {
  std::uniform_real_distribution<float> dist_x(-FIELD_HALF_W, FIELD_HALF_W);
  std::uniform_real_distribution<float> dist_y(-FIELD_HALF_H, FIELD_HALF_H);
  for (auto& p : particles) {
    p.state = Eigen::Vector2f(dist_x(generator), dist_y(generator));
    p.weight = 1.0f / N;
    p.is_sensor_updated = false;
  }
  recompute_estimate();
}

void ParticleFilter::initialize(float center_x, float center_y, float spread) {
  std::normal_distribution<float> dist_x(center_x, spread);
  std::normal_distribution<float> dist_y(center_y, spread);
  for (auto& p : particles) {
    p.state = Eigen::Vector2f(
        std::clamp(dist_x(generator), -FIELD_HALF_W, FIELD_HALF_W),
        std::clamp(dist_y(generator), -FIELD_HALF_H, FIELD_HALF_H));
    p.weight = 1.0f / N;
    p.is_sensor_updated = false;
  }
  recompute_estimate();
}

float ParticleFilter::cheap_norm_pdf(float x) {
  // Fast rational approximation of the standard normal PDF (from Echo).
  // Only relative magnitudes matter for particle weighting.
  constexpr float a = 0.3989422804014337f;  // 1 / sqrt(2 * PI)
  constexpr float e = 0.59422804014337f;
  return a / (1.0f + e * x * x * x * x);
}

float ParticleFilter::compute_likelihood(float predicted, float actual) {
  float z = (predicted - actual) / sigma_sensor;
  return cheap_norm_pdf(z);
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

bool ParticleFilter::out_of_field(const Eigen::Vector2f& pos) {
  return pos.x() > FIELD_HALF_W || pos.x() < -FIELD_HALF_W ||
         pos.y() > FIELD_HALF_H || pos.y() < -FIELD_HALF_H;
}

void ParticleFilter::update_motion(float delta_x, float delta_y) {
  float displacement = std::sqrt(delta_x * delta_x + delta_y * delta_y);
  // Minimum noise floor so particles can spread even when stationary,
  // allowing sensor-only correction (Echo pattern).
  float noise_sigma = std::max(sigma_motion * displacement, 0.05f);

  std::normal_distribution<float> noise(0.0f, noise_sigma);
  std::uniform_real_distribution<float> field_x(-FIELD_HALF_W, FIELD_HALF_W);
  std::uniform_real_distribution<float> field_y(-FIELD_HALF_H, FIELD_HALF_H);

  for (auto& p : particles) {
    p.state.x() += delta_x + noise(generator);
    p.state.y() += delta_y + noise(generator);

    // Out-of-field particles are respawned randomly (Echo pattern)
    // instead of clamped, to avoid accumulating particles at walls.
    if (out_of_field(p.state)) {
      p.state.x() = field_x(generator);
      p.state.y() = field_y(generator);
    }
  }
  recompute_estimate();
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

  // Guard: if no particles were sensor-updated this cycle, skip resampling
  // to avoid degenerate behaviour (Echo pattern: totalWeight == 0 guard).
  if (sum_updated == 0.0) return;

  for (auto& p : particles) {
    if (p.is_sensor_updated) {
      p.weight *= (1.0 - sum_not_updated) / sum_updated;
    }
  }

  // Copy into reusable buffer instead of allocating each cycle
  for (int k = 0; k < N; ++k) old_particles[k] = particles[k];

  std::uniform_real_distribution<float> dist(0.0f, 1.0f / N);
  float r = dist(generator);
  float c = old_particles[0].weight;
  int i = 0;
  for (int m = 0; m < N; ++m) {
    float U = r + m * (1.0f / N);
    while (U > c && i < N - 1) {
      ++i;
      c += old_particles[i].weight;
    }
    particles[m] = old_particles[i];
    particles[m].weight = 1.0f / N;
    particles[m].is_sensor_updated = false;
  }
  recompute_estimate();
}

void ParticleFilter::recompute_estimate() {
  // After resampling or motion-only updates all weights are equal (1/N),
  // so the weighted mean collapses to the simple arithmetic mean (Echo pattern).
  float x_sum = 0.0f, y_sum = 0.0f;
  for (const auto& p : particles) {
    x_sum += p.state.x();
    y_sum += p.state.y();
  }
  cached_estimate =
      Eigen::Vector2f(x_sum / static_cast<float>(N),
                      y_sum / static_cast<float>(N));
}

Eigen::Vector2f ParticleFilter::estimate() const { return cached_estimate; }

float ParticleFilter::raycast(const Eigen::Vector2f& position,
                              float angle_rad) {
  float cos_a = std::cos(angle_rad);
  float sin_a = std::sin(angle_rad);
  float t = std::numeric_limits<float>::max();

  if (cos_a != 0) {
    float t1 = (-FIELD_HALF_W - position.x()) / cos_a;
    float t2 = (FIELD_HALF_W - position.x()) / cos_a;
    if (t1 > 0) t = std::min(t, t1);
    if (t2 > 0) t = std::min(t, t2);
  }
  if (sin_a != 0) {
    float t3 = (-FIELD_HALF_H - position.y()) / sin_a;
    float t4 = (FIELD_HALF_H - position.y()) / sin_a;
    if (t3 > 0) t = std::min(t, t3);
    if (t4 > 0) t = std::min(t, t4);
  }
  return t;
}
