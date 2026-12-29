#include "mcl.hpp"

#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "tracking/rand.h"

static constexpr float two_pi = 6.28318530718f;
static constexpr float parallel_tolerance = 1e-9f;
static constexpr float outlier_likelihood = 0.05f;
static constexpr float millimeters_per_inch = 25.4f;
static constexpr std::int32_t no_distance_detection = 9999;

static constexpr float fast_gain = 0.1f;
static constexpr float slow_gain = 0.001f;
static constexpr float resample_ratio = 0.9f;
static constexpr float max_injection_fraction = 0.2f;
static constexpr float injection_sd = 1.5f;

/**
 * Horizontal sum of four NEON float lanes.
 * Compatible with ARMv7 NEON.
 */
static inline float horizontalSum(float32x4_t value) {
  float32x2_t pair = vadd_f32(
    vget_low_f32(value),
    vget_high_f32(value)
  );
  pair = vpadd_f32(pair, pair);
  return vget_lane_f32(pair, 0);
}

RangeReadings RangeReadings::fromMillimeters(const std::array<std::int32_t, 4>& readings) {
  RangeReadings ranges;
  for (std::size_t i = 0; i < readings.size(); ++i) {
    const std::int32_t reading = readings[i];

    if (reading > 0 &&
      reading != no_distance_detection &&
      reading != std::numeric_limits<std::int32_t>::max()) {

      ranges.distance[i] = static_cast<float>(reading) / millimeters_per_inch;
    }
  }

  return ranges;
}

MCL::MCL(
  float min_x,
  float max_x,
  float min_y,
  float max_y,
  const std::vector<Wall>& walls,
  const std::array<RangeSensor, 4>& sensors,
  const MCLConfig& config
):
  min_x_(min_x),
  max_x_(max_x),
  min_y_(min_y),
  max_y_(max_y),
  walls_(walls),
  sensors_(sensors),
  cfg_(config)
{
  // Keep your existing configuration validation,
  // but validate the bounds as well.

  if (!std::isfinite(min_x_) || !std::isfinite(max_x_) ||
      !std::isfinite(min_y_) || !std::isfinite(max_y_) ||
      min_x_ >= max_x_ || min_y_ >= max_y_) {
    throw std::invalid_argument("Invalid MCL field boundaries");
  }

  const std::size_t count =
    std::max<std::size_t>(20, cfg_.particle_count);

  particles_.resize(count);
  next_.resize(count);

  resetUniform();
}

void MCL::clampToField(std::size_t i) {
  particles_.x[i] = std::clamp(particles_.x[i], min_x_, max_x_);
  particles_.y[i] = std::clamp(particles_.y[i], min_y_, max_y_);
}

void MCL::resetWeights(float theta) {
  heading_ = theta;
  fast_likelihood_ = 0.0f;
  slow_likelihood_ = 0.0f;

  const float uniform_weight = 1.0f / static_cast<float>(particles_.size());

  std::fill(
    particles_.weight.begin(),
    particles_.weight.end(),
    uniform_weight
  );

  estimate_ = weightedMean();
}

void MCL::resetUniform(float theta) {
  if (!std::isfinite(theta)) {return;}

  for (std::size_t i = 0; i < particles_.size(); ++i) {
    particles_.x[i] = randNum::getUni() * (max_x_ - min_x_);
    particles_.y[i] = randNum::getUni() * (max_y_ - min_y_);
  }

  resetWeights(theta);
}

void MCL::resetGaussian(const Pose& mean, float position_sd) {
  if (!std::isfinite(mean.x) ||
    !std::isfinite(mean.y) ||
    !std::isfinite(mean.theta) ||
    !std::isfinite(position_sd) ||
    position_sd < 0.0f) {
    return;
  }

  for (std::size_t i = 0; i < particles_.size(); ++i) {
    particles_.x[i] = randNum::getNorm(mean.x, position_sd);
    particles_.y[i] = randNum::getNorm(mean.y, position_sd);
    clampToField(i);
  }

  resetWeights(mean.theta);
}

void MCL::predictField(float dx, float dy, float theta) {
  heading_ = theta;

  const bool moving = dx != 0.0f || dy != 0.0f;
  const std::size_t count = particles_.size();

  if (moving && cfg_.translation_noise > 0.0f) {
    // Random noise generation remains scalar.
    for (std::size_t i = 0; i < count; ++i) {
      particles_.x[i] += dx + randNum::getNorm(0.0f, cfg_.translation_noise);
      particles_.y[i] += dy + randNum::getNorm(0.0f, cfg_.translation_noise);

      clampToField(i);
    }

    return;
  }

  // No random noise: vectorize translation and field clamping.
  const float32x4_t vx = vdupq_n_f32(dx);
  const float32x4_t vy = vdupq_n_f32(dy);

  const float32x4_t min_x = vdupq_n_f32(min_x_);
  const float32x4_t min_y = vdupq_n_f32(min_y_);
  const float32x4_t max_x = vdupq_n_f32(max_x_);
  const float32x4_t max_y = vdupq_n_f32(max_y_);

  std::size_t i = 0;

  for (; i + 4 <= count; i += 4) {
    float32x4_t x = vld1q_f32(&particles_.x[i]);
    float32x4_t y = vld1q_f32(&particles_.y[i]);

    x = vaddq_f32(x, vx);
    y = vaddq_f32(y, vy);

    x = vmaxq_f32(x, min_x);
    y = vmaxq_f32(y, min_y);

    x = vminq_f32(x, max_x);
    y = vminq_f32(y, max_y);

    vst1q_f32(&particles_.x[i], x);
    vst1q_f32(&particles_.y[i], y);
  }

  for (; i < count; ++i) {
    particles_.x[i] += dx;
    particles_.y[i] += dy;

    clampToField(i);
  }
}

bool MCL::update(
  float dX,
  float dY,
  float theta,
  const RangeReadings& readings
) {
  if (!std::isfinite(dX) ||
      !std::isfinite(dY) ||
      !std::isfinite(theta)) {
      return false;
  }

  predictField(dX, dY, theta);
  update(readings);

  return true;
}

bool MCL::updateFromOdometry(
  float odom_dx,
  float odom_dy,
  float clockwise_rotation,
  float odometry_to_field,
  const RangeReadings& readings
) {
  if (!std::isfinite(odom_dx) ||
    !std::isfinite(odom_dy) ||
    !std::isfinite(clockwise_rotation) ||
    !std::isfinite(odometry_to_field))
  {return false;}

  const float cosine = std::cos(odometry_to_field);
  const float sine = std::sin(odometry_to_field);

  const float dx = odom_dx * cosine - odom_dy * sine;
  const float dy = odom_dx * sine + odom_dy * cosine;

  return update(
    dx,
    dy,
    odometry_to_field - clockwise_rotation,
    readings
  );
}

void MCL::predict(float local_dx, float local_dy, float dtheta) {
  const float theta = heading_ + dtheta;
  const float midpoint = heading_ + 0.5f * dtheta;

  const float cosine = std::cos(midpoint);
  const float sine = std::sin(midpoint);

  const float dx = local_dx * cosine - local_dy * sine;
  const float dy = local_dx * sine + local_dy * cosine;

  if (!std::isfinite(dx) ||
    !std::isfinite(dy) ||
    !std::isfinite(theta))
  {return;}

  predictField(dx, dy, theta);
  estimate_ = weightedMean();
}

float MCL::raycast(
  float x,
  float y,
  float ray_x,
  float ray_y
) const {
  float nearest = std::numeric_limits<float>::infinity();

  for (const Wall& wall : walls_) {
    const float wall_x = wall.x2 - wall.x1;
    const float wall_y = wall.y2 - wall.y1;

    const float determinant = ray_x * wall_y - ray_y * wall_x;

    if (std::abs(determinant) < parallel_tolerance) {continue;}

    const float offset_x = wall.x1 - x;
    const float offset_y = wall.y1 - y;

    const float distance = (offset_x * wall_y - offset_y * wall_x) / determinant;

    const float fraction = (offset_x * ray_y - offset_y * ray_x) / determinant;

    if (
      distance >= 0.0f &&
      fraction >= 0.0f &&
      fraction <= 1.0f
    ) {nearest = std::min(nearest, distance);}
  }

  return nearest;
}

void MCL::update(const RangeReadings& readings) {
  const  float cosine = std::cos(heading_);
  const float sine = std::sin(heading_);

  std::array<Observation, 4> observations{};
  std::size_t observation_count = 0;

  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const float distance = readings.distance[i];

    if (
      !std::isfinite(distance) ||
      distance <= 0.0f ||
      distance > cfg_.max_range)
    {continue;}

    const RangeSensor& sensor = sensors_[i];
    const float angle = heading_ + sensor.angle;

    observations[observation_count++] = {
      sensor.x * cosine - sensor.y * sine,
      sensor.x * sine + sensor.y * cosine,
      -std::sin(angle),
      std::cos(angle),
      distance
    };
  }

  if (observation_count == 0) {
    estimate_ = weightedMean();
    return;
  }

  float total_weight = 0.0f;
  float total_likelihood = 0.0f;

  const std::size_t count = particles_.size();

  // Raycasting and likelihood evaluation remain scalar.
  for (std::size_t p = 0; p < count; ++p) {
    float likelihood = 1.0f;

    for (std::size_t i = 0; i < observation_count; ++i) {
      const Observation& observation = observations[i];

      const float expected = raycast(
        particles_.x[p] + observation.offset_x,
        particles_.y[p] + observation.offset_y,
        observation.ray_x,
        observation.ray_y
      );
      const float error = (observation.distance - expected) / cfg_.range_sigma;
      const float match = std::exp(-0.5f * error * error);
      likelihood *= outlier_likelihood + (1.0f - outlier_likelihood) * match;
    }

    particles_.weight[p] *= likelihood;

    total_weight += particles_.weight[p];
    total_likelihood += likelihood;
  }

  if (total_weight <= 0.0f || !std::isfinite(total_weight)) {
    resetWeights(heading_);
    return;
  }

  // Normalize weights using NEON.
  const float inverse_total = 1.0f / total_weight;
  const float32x4_t inv = vdupq_n_f32(inverse_total);

  std::size_t i = 0;

  for (; i + 4 <= count; i += 4) {
    float32x4_t w = vld1q_f32(&particles_.weight[i]);

    w = vmulq_f32(w, inv);

    vst1q_f32(&particles_.weight[i], w);
  }

  for (; i < count; ++i) { particles_.weight[i] *= inverse_total;}

  estimate_ = weightedMean();
  const float particle_count = static_cast<float>(count);
  const float mean_likelihood = std::pow(
    total_likelihood / particle_count,
    1.0f / static_cast<float>(observation_count)
  );

  if (slow_likelihood_ == 0.0f) {
    fast_likelihood_ = mean_likelihood;
    slow_likelihood_ = mean_likelihood;
  }

  fast_likelihood_ += fast_gain * (mean_likelihood - fast_likelihood_);
  slow_likelihood_ += slow_gain * (mean_likelihood - slow_likelihood_);
  const float ratio = fast_likelihood_ / slow_likelihood_;

  if (effectiveSampleSize() < cfg_.min_effective_fraction * particle_count || ratio < resample_ratio) {resample(ratio);}
}

void MCL::resample(float likelihood_ratio) {
  const std::size_t count = particles_.size();

  const float fraction = std::clamp(
    1.0f - likelihood_ratio,
    0.0f,
    max_injection_fraction
  );

  const std::size_t inject = static_cast<std::size_t>(static_cast<float>(count) * fraction);
  const std::size_t keep = count - inject;

  const float weight = 1.0f / static_cast<float>(count);
  const float step = 1.0f / static_cast<float>(keep);
  const float start = randNum::getUni() * step;

  std::size_t source = 0;
  float cumulative = particles_.weight[0];

  // Systematic resampling into the separate SoA buffers.
  for (std::size_t i = 0; i < keep; ++i) {
    const float target = start + static_cast<float>(i) * step;

    while (target >= cumulative && source + 1 < count) {
      ++source;
      cumulative += particles_.weight[source];
    }

    next_.x[i] = particles_.x[source];
    next_.y[i] = particles_.y[source];
    next_.weight[i] = weight;
  }

  // Inject new particles around the current estimate.
  for (std::size_t i = keep; i < count; ++i) {
    next_.x[i] = randNum::getNorm(estimate_.x, injection_sd);
    next_.y[i] = randNum::getNorm(estimate_.y, injection_sd);

    next_.weight[i] = weight;

    next_.x[i] = std::clamp(next_.x[i], min_x_, max_x_);
    next_.y[i] = std::clamp(next_.y[i], min_y_, max_y_);
  }

  particles_.swap(next_);
}

Pose MCL::weightedMean() const {
  const std::size_t count = particles_.size();

  float32x4_t sum_x = vdupq_n_f32(0.0f);
  float32x4_t sum_y = vdupq_n_f32(0.0f);

  std::size_t i = 0;

  for (; i + 4 <= count; i += 4) {
    const float32x4_t x = vld1q_f32(&particles_.x[i]);
    const float32x4_t y = vld1q_f32(&particles_.y[i]);
    const float32x4_t w = vld1q_f32(&particles_.weight[i]);

    sum_x = vmlaq_f32(sum_x, x, w);
    sum_y = vmlaq_f32(sum_y, y, w);
  }

  float x_total = horizontalSum(sum_x);
  float y_total = horizontalSum(sum_y);

  // Handle any remaining particles.
  for (; i < count; ++i) {
    x_total += particles_.x[i] * particles_.weight[i];
    y_total += particles_.y[i] * particles_.weight[i];
  }

  return Pose{x_total, y_total, heading_};
}

Pose MCL::estimate() const {return estimate_;}

float MCL::effectiveSampleSize() const {
  const std::size_t count = particles_.size();

  const float* weights = particles_.weight.data();

  float32x4_t sum = vdupq_n_f32(0.0f);

  std::size_t i = 0;

  for (; i + 4 <= count; i += 4) {
      const float32x4_t w = vld1q_f32(weights + i);

      sum = vmlaq_f32(sum, w, w);
  }

  float total = horizontalSum(sum);

  for (; i < count; ++i) {
      total += weights[i] * weights[i];
  }

  return total > 0.0f ? 1.0f / total : 0.0f;
}

std::size_t MCL::particleCount() const {
  return particles_.size();
}