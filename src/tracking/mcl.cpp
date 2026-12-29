
#include "mcl.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace localization {

namespace {

constexpr float two_pi = 6.28318530718f;
constexpr float parallel_tolerance = 1e-9f;
constexpr float outlier_likelihood = 0.05f;
constexpr float millimeters_per_inch = 25.4f;
constexpr std::int32_t no_distance_detection = 9999;

constexpr float fast_gain = 0.1f;
constexpr float slow_gain = 0.001f;
constexpr float resample_ratio = 0.9f;
constexpr float max_injection_fraction = 0.2f;
constexpr float injection_sd = 1.5f;

struct Observation {
    float offset_x;
    float offset_y;
    float ray_x;
    float ray_y;
    float distance;
};

} // namespace

RangeReadings RangeReadings::fromMillimeters(
    const std::array<std::int32_t, 4>& readings
) {
    RangeReadings ranges;

    for (std::size_t i = 0; i < readings.size(); ++i) {
        const std::int32_t reading = readings[i];

        if (reading > 0 &&
            reading != no_distance_detection &&
            reading != std::numeric_limits<std::int32_t>::max()) {
            ranges.distance[i] =
                static_cast<float>(reading) / millimeters_per_inch;
        }
    }

    return ranges;
}

MCL::MCL(
    float field_width,
    float field_height,
    const std::vector<Wall>& walls,
    const std::array<RangeSensor, 4>& sensors,
    const MCLConfig& config
)
    : width_(field_width),
      height_(field_height),
      walls_(walls),
      sensors_(sensors),
      cfg_(config) {

    if (!std::isfinite(width_) || width_ <= 0.0f ||
        !std::isfinite(height_) || height_ <= 0.0f ||
        !std::isfinite(cfg_.range_sigma) || cfg_.range_sigma <= 0.0f ||
        !std::isfinite(cfg_.max_range) || cfg_.max_range <= 0.0f ||
        !std::isfinite(cfg_.translation_noise) ||
        cfg_.translation_noise < 0.0f ||
        !std::isfinite(cfg_.min_effective_fraction) ||
        cfg_.min_effective_fraction < 0.0f ||
        cfg_.min_effective_fraction > 1.0f) {

        throw std::invalid_argument(
            "Invalid MCL field dimensions or configuration"
        );
    }

    const std::size_t count =
        std::max<std::size_t>(20, cfg_.particle_count);

    particles_.resize(count);
    next_.resize(count);

    resetUniform();
}

void MCL::clampToField(Particle& particle) const {
    particle.x = std::clamp(particle.x, 0.0f, width_);
    particle.y = std::clamp(particle.y, 0.0f, height_);
}

void MCL::resetWeights(float theta) {
    heading_ = theta;
    fast_likelihood_ = 0.0f;
    slow_likelihood_ = 0.0f;

    const float uniform_weight =
        1.0f / static_cast<float>(particles_.size());

    for (Particle& particle : particles_) {
        particle.weight = uniform_weight;
    }

    estimate_ = weightedMean();
}

void MCL::resetUniform(float theta) {
    if (!std::isfinite(theta)) {
        return;
    }

    for (Particle& particle : particles_) {
        particle.x = randNum::getUni() * width_;
        particle.y = randNum::getUni() * height_;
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

    for (Particle& particle : particles_) {
        particle.x = randNum::getNorm(mean.x, position_sd);
        particle.y = randNum::getNorm(mean.y, position_sd);

        clampToField(particle);
    }

    resetWeights(mean.theta);
}

void MCL::predictField(float dx, float dy, float theta) {
    heading_ = theta;

    const bool moving = dx != 0.0f || dy != 0.0f;

    for (Particle& particle : particles_) {
        particle.x += dx;
        particle.y += dy;

        if (moving && cfg_.translation_noise > 0.0f) {
            particle.x += randNum::getNorm(0.0f, cfg_.translation_noise);
            particle.y += randNum::getNorm(0.0f, cfg_.translation_noise);
        }

        clampToField(particle);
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
        !std::isfinite(odometry_to_field)) {
        return false;
    }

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
        !std::isfinite(theta)) {
        return;
    }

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

        const float determinant =
            ray_x * wall_y - ray_y * wall_x;

        if (std::abs(determinant) < parallel_tolerance) {
            continue;
        }

        const float offset_x = wall.x1 - x;
        const float offset_y = wall.y1 - y;

        const float distance =
            (offset_x * wall_y - offset_y * wall_x) / determinant;

        const float fraction =
            (offset_x * ray_y - offset_y * ray_x) / determinant;

        if (distance >= 0.0f &&
            fraction >= 0.0f &&
            fraction <= 1.0f) {
            nearest = std::min(nearest, distance);
        }
    }

    return nearest;
}

void MCL::update(const RangeReadings& readings) {
    const float cosine = std::cos(heading_);
    const float sine = std::sin(heading_);

    std::array<Observation, 4> observations{};
    std::size_t observation_count = 0;

    for (std::size_t i = 0; i < sensors_.size(); ++i) {
        const float distance = readings.distance[i];

        if (!std::isfinite(distance) ||
            distance <= 0.0f ||
            distance > cfg_.max_range) {
            continue;
        }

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

    for (Particle& particle : particles_) {
        float likelihood = 1.0f;

        for (std::size_t i = 0; i < observation_count; ++i) {
            const Observation& observation = observations[i];

            const float expected = raycast(
                particle.x + observation.offset_x,
                particle.y + observation.offset_y,
                observation.ray_x,
                observation.ray_y
            );

            const float error =
                (observation.distance - expected) / cfg_.range_sigma;

            const float match = std::exp(-0.5f * error * error);

            likelihood *=
                outlier_likelihood +
                (1.0f - outlier_likelihood) * match;
        }

        particle.weight *= likelihood;

        total_weight += particle.weight;
        total_likelihood += likelihood;
    }

    if (total_weight <= 0.0f || !std::isfinite(total_weight)) {
        resetWeights(heading_);
        return;
    }

    for (Particle& particle : particles_) {
        particle.weight /= total_weight;
    }

    estimate_ = weightedMean();

    const float count = static_cast<float>(particles_.size());

    const float mean_likelihood = std::pow(
        total_likelihood / count,
        1.0f / static_cast<float>(observation_count)
    );

    if (slow_likelihood_ == 0.0f) {
        fast_likelihood_ = mean_likelihood;
        slow_likelihood_ = mean_likelihood;
    }

    fast_likelihood_ +=
        fast_gain * (mean_likelihood - fast_likelihood_);

    slow_likelihood_ +=
        slow_gain * (mean_likelihood - slow_likelihood_);

    const float ratio = fast_likelihood_ / slow_likelihood_;

    if (effectiveSampleSize() <
            cfg_.min_effective_fraction * count ||
        ratio < resample_ratio) {
        resample(ratio);
    }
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
  float cumulative = particles_.front().weight;

  for (std::size_t i = 0; i < keep; ++i) {
    const float target = start + static_cast<float>(i) * step;

    while (target >= cumulative && source + 1 < count) {
        cumulative += particles_[++source].weight;
    }

    next_[i] = {
        particles_[source].x,
        particles_[source].y,
        weight
    };
  }

  for (std::size_t i = keep; i < count; ++i) {
    next_[i] = {
      randNum::getNorm(estimate_.x, injection_sd),
      randNum::getNorm(estimate_.y, injection_sd),
      weight
    };

    clampToField(next_[i]);
  }

  particles_.swap(next_);
}

Pose MCL::weightedMean() const {
  Pose pose{0.0f, 0.0f, heading_};

  for (const Particle& particle : particles_) {
    pose.x += particle.weight * particle.x;
    pose.y += particle.weight * particle.y;
  }

  return pose;
}

Pose MCL::estimate() const {
    return estimate_;
}

float MCL::effectiveSampleSize() const {
  float sum = 0.0f;
  for (const Particle& particle : particles_) {
    sum += particle.weight * particle.weight;
  }
  return 1.0f / sum;
}

std::size_t MCL::particleCount() const {
    return particles_.size();
}

} // namespace localization