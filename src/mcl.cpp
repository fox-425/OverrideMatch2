#include "mcl.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace localization {

namespace {

/*
 * Keep a small likelihood for returns from game objects or a missed wall.
 * Other sensors can still give useful evidence when one reading disagrees.
 */
constexpr double two_pi = 6.28318530717958647692;
constexpr double parallel_tolerance = 1e-9;
constexpr double outlier_likelihood = 0.05;
constexpr double millimeters_per_inch = 25.4;
constexpr std::int32_t no_distance_detection = 9999;

/*
 * The adaptive resampler compares recent sensor agreement with its slower
 * average. The injected particles explore a small region around the
 * last estimate as agreement drops.
 */
constexpr double fast_gain = 0.1;
constexpr double slow_gain = 0.001;
constexpr double resample_ratio = 0.9;
constexpr double max_injection_fraction = 0.2;
constexpr double injection_sd = 1.5;

/*
 * Sensor orientation is shared by the whole cloud. Prepare each usable
 * measurement and its field-relative ray once per update.
 */
struct Observation {
    double offset_x;
    double offset_y;
    double ray_x;
    double ray_y;
    double distance;
};

} // namespace

/*
 * PROS reports 9999 for an undetected target and INT32_MAX for a device
 * error. Drop those values before applying the filter's range limit.
 */
RangeReadings RangeReadings::fromMillimeters(const std::array<std::int32_t, 4>& readings) {
  RangeReadings ranges;
  for (std::size_t i = 0; i < readings.size(); ++i) {
    const std::int32_t reading = readings[i];
    if (reading > 0 && reading != no_distance_detection
        && reading != std::numeric_limits<std::int32_t>::max()) {
      ranges.distance[i] = reading / millimeters_per_inch;
    }
  }
  return ranges;
}

MCL::MCL(
    double field_width,
    double field_height,
    const std::vector<Wall>& walls,
    const std::array<RangeSensor, 4>& sensors,
    const MCLConfig& config
)
    : width_(field_width), height_(field_height), walls_(walls),
      sensors_(sensors), cfg_(config) {
    if (!std::isfinite(width_) || width_ <= 0.0
        || !std::isfinite(height_) || height_ <= 0.0
        || !std::isfinite(cfg_.range_sigma) || cfg_.range_sigma <= 0.0
        || !std::isfinite(cfg_.max_range) || cfg_.max_range <= 0.0
        || !std::isfinite(cfg_.translation_noise) || cfg_.translation_noise < 0.0
        || !std::isfinite(cfg_.min_effective_fraction)
        || cfg_.min_effective_fraction < 0.0 || cfg_.min_effective_fraction > 1.0) {
        throw std::invalid_argument("Invalid MCL field dimensions or configuration");
    }

    /*
     * Allocate both buffers once. Each resample fills the spare buffer
     * before swapping it with the current one.
     */
    const std::size_t count = std::max<std::size_t>(20, cfg_.particle_count);
    particles_.resize(count);
    next_.resize(count);
    resetUniform();
}

/*
 * The existing xorshift generator provides a repeatable uniform draw
 * strictly between zero and one. Box-Muller turns two draws into a
 * unit-standard-deviation Gaussian sample.
 */
double MCL::uniform01() {
    std::uint32_t x = rng_state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state_ = x;
    return (static_cast<double>(x) + 0.5) / 4294967296.0;
}

double MCL::gaussian() {
    const double radius = std::sqrt(-2.0 * std::log(uniform01()));
    return radius * std::cos(two_pi * uniform01());
}

/*
 * Limit candidate robot centers to the field and restart the sensor
 * agreement averages whenever the cloud is initialized.
 */
void MCL::clampToField(Particle& particle) const {
    particle.x = std::clamp(particle.x, 0.0, width_);
    particle.y = std::clamp(particle.y, 0.0, height_);
}

void MCL::resetWeights(double theta) {
    heading_ = theta;
    fast_likelihood_ = 0.0;
    slow_likelihood_ = 0.0;
    const double uniform_weight = 1.0 / static_cast<double>(particles_.size());
    for (Particle& particle : particles_) {
        particle.weight = uniform_weight;
    }
    estimate_ = weightedMean();
}

void MCL::resetUniform(double theta) {
    if (!std::isfinite(theta)) {
        return;
    }
    for (Particle& particle : particles_) {
        particle.x = uniform01() * width_;
        particle.y = uniform01() * height_;
    }
    resetWeights(theta);
}

void MCL::resetGaussian(const Pose& mean, double position_sd) {
    if (!std::isfinite(mean.x) || !std::isfinite(mean.y) || !std::isfinite(mean.theta)
        || !std::isfinite(position_sd) || position_sd < 0.0) {
        return;
    }
    for (Particle& particle : particles_) {
        particle.x = mean.x + gaussian() * position_sd;
        particle.y = mean.y + gaussian() * position_sd;
        clampToField(particle);
    }
    resetWeights(mean.theta);
}

/*
 * Apply field displacement as supplied by odometry. During movement, add
 * independent X/Y noise to represent slip and tracking error. Heading
 * follows the one rotation input for the entire particle set.
 */
void MCL::predictField(double dx, double dy, double theta) {
    heading_ = theta;
    const bool moving = dx != 0.0 || dy != 0.0;
    for (Particle& particle : particles_) {
        particle.x += dx;
        particle.y += dy;
        if (moving && cfg_.translation_noise > 0.0) {
            particle.x += gaussian() * cfg_.translation_noise;
            particle.y += gaussian() * cfg_.translation_noise;
        }
        clampToField(particle);
    }
}

bool MCL::update(double dX, double dY, double theta, const RangeReadings& readings) {
    if (!std::isfinite(dX) || !std::isfinite(dY) || !std::isfinite(theta)) {
        return false;
    }
    predictField(dX, dY, theta);
    update(readings);
    return true;
}

/*
 * Rotate the odometry's X/Y into the field map. The heading uses the same
 * fixed offset and negates the clockwise IMU rotation.
 */
bool MCL::updateFromOdometry(
    double odom_dx,
    double odom_dy,
    double clockwise_rotation,
    double odometry_to_field,
    const RangeReadings& readings
) {
  const double cosine = std::cos(odometry_to_field);
  const double sine = std::sin(odometry_to_field);
  const double dx = odom_dx * cosine - odom_dy * sine;
  const double dy = odom_dx * sine + odom_dy * cosine;
  return update(dx, dy, odometry_to_field - clockwise_rotation, readings);
}

void MCL::predict(double local_dx, double local_dy, double dtheta) {
  const double theta = heading_ + dtheta;
  const double midpoint = heading_ + 0.5 * dtheta;
  const double cosine = std::cos(midpoint);
  const double sine = std::sin(midpoint);
  const double dx = local_dx * cosine - local_dy * sine;
  const double dy = local_dx * sine + local_dy * cosine;
  if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(theta)) {
    return;
  }
  predictField(dx, dy, theta);
  estimate_ = weightedMean();
}

/*
 * Solve the intersection with each wall using two parameters. The ray
 * parameter is the distance along the unit beam and must be nonnegative.
 * The segment parameter must be between zero and one. Use the nearest hit.
 */
double MCL::raycast(double x, double y, double ray_x, double ray_y) const {
  double nearest = std::numeric_limits<double>::infinity();
  for (const Wall& wall : walls_) {
    const double wall_x = wall.x2 - wall.x1;
    const double wall_y = wall.y2 - wall.y1;
    const double determinant = ray_x * wall_y - ray_y * wall_x;
    if (std::abs(determinant) < parallel_tolerance) {
      continue;
    }

    const double offset_x = wall.x1 - x;
    const double offset_y = wall.y1 - y;
    const double distance = (offset_x * wall_y - offset_y * wall_x) / determinant;
    const double fraction = (offset_x * ray_y - offset_y * ray_x) / determinant;
    if (distance >= 0.0 && fraction >= 0.0 && fraction <= 1.0) {
      nearest = std::min(nearest, distance);
    }
  }
  return nearest;
}

void MCL::update(const RangeReadings& readings) {
  const double cosine = std::cos(heading_);
  const double sine = std::sin(heading_);
  std::array<Observation, 4> observations{};
  std::size_t observation_count = 0;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
      const double distance = readings.distance[i];
      if (!std::isfinite(distance) || distance <= 0.0 || distance > cfg_.max_range) {
          continue;
      }

      /*
        * Rotate the lens offset to field axes. A beam points along +Y
        * at zero and toward -X as the heading turns counterclockwise.
        */
      const RangeSensor& sensor = sensors_[i];
      const double angle = heading_ + sensor.angle;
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

  /*
    * Multiply each prior weight by the likelihood of the observed ranges.
    * A Gaussian peak rewards agreement. The likelihood floor keeps an
    * unexpected return from eliminating a good position entirely.
    */
  double total_weight = 0.0;
  double total_likelihood = 0.0;
  for (Particle& particle : particles_) {
    double likelihood = 1.0;
    for (std::size_t i = 0; i < observation_count; ++i) {
      const Observation& observation = observations[i];
      const double expected = raycast(
        particle.x + observation.offset_x,
        particle.y + observation.offset_y,
        observation.ray_x,
        observation.ray_y
      );
      const double error = (observation.distance - expected) / cfg_.range_sigma;
      const double match = std::exp(-0.5 * error * error);
      likelihood *= outlier_likelihood + (1.0 - outlier_likelihood) * match;
    }
    particle.weight *= likelihood;
    total_weight += particle.weight;
    total_likelihood += likelihood;
  }
  for (Particle& particle : particles_) {
      particle.weight /= total_weight;
  }
  estimate_ = weightedMean();

  /*
    * Track fast and slow sensor agreement on a per-sensor scale. Taking
    * the root of the mean likelihood keeps the resampling signal comparable
    * when the number of usable sensors changes. The particle weights still
    * use the combined likelihood.
    */
  const double count = static_cast<double>(particles_.size());
  const double mean_likelihood = std::pow(
    total_likelihood / count,
    1.0 / static_cast<double>(observation_count)
  );
  if (slow_likelihood_ == 0.0) {
    fast_likelihood_ = mean_likelihood;
    slow_likelihood_ = mean_likelihood;
  }
  fast_likelihood_ += fast_gain * (mean_likelihood - fast_likelihood_);
  slow_likelihood_ += slow_gain * (mean_likelihood - slow_likelihood_);
  const double ratio = fast_likelihood_ / slow_likelihood_;
  if (effectiveSampleSize() < cfg_.min_effective_fraction * count || ratio < resample_ratio) {
    resample(ratio);
  }
}

/*
 * California High Robotics' 1516X adaptive resampling. Draw one random
 * offset and walk the cumulative weights using evenly spaced sample points.
 * Reserve up to 20 percent of the cloud for Gaussian samples near the
 * current estimate when sensor agreement falls. Restore equal weights for
 * all replacement particles.
 * https://github.com/calhighrobotics/push_back_x/blob/f7efbe4f293f74d860a26e57efd8d1a8bd6dbaf3/src/localization/MCL.cpp#L212-L252
 */
void MCL::resample(double likelihood_ratio) {
  const std::size_t count = particles_.size();
  const double fraction = std::clamp(1.0 - likelihood_ratio, 0.0, max_injection_fraction);
  const std::size_t inject = static_cast<std::size_t>(static_cast<double>(count) * fraction);
  const std::size_t keep = count - inject;
  const double weight = 1.0 / static_cast<double>(count);
  const double step = 1.0 / static_cast<double>(keep);
  const double start = uniform01() * step;

  std::size_t source = 0;
  double cumulative = particles_.front().weight;
  for (std::size_t i = 0; i < keep; ++i) {
    const double target = start + static_cast<double>(i) * step;
    while (target >= cumulative && source + 1 < count) {
      cumulative += particles_[++source].weight;
    }
    next_[i] = {particles_[source].x, particles_[source].y, weight};
  }
  for (std::size_t i = keep; i < count; ++i) {
    next_[i] = {
      estimate_.x + gaussian() * injection_sd,
      estimate_.y + gaussian() * injection_sd,
      weight
    };
    clampToField(next_[i]);
  }
  particles_.swap(next_);
}

/*
 * Average X/Y with normalized weights. The heading is copied from the
 * continuous rotation state without angle arithmetic on the particles.
 */
Pose MCL::weightedMean() const {
  Pose pose{0.0, 0.0, heading_};
  for (const Particle& particle : particles_) {
    pose.x += particle.weight * particle.x;
    pose.y += particle.weight * particle.y;
  }
  return pose;
}

Pose MCL::estimate() const {
  return estimate_;
}

/*
 * Equal weights give the full particle count. A lower result indicates
 * that fewer particles hold most of the probability.
 */
double MCL::effectiveSampleSize() const {
  double sum = 0.0;
  for (const Particle& particle : particles_) {
    sum += particle.weight * particle.weight;
  }
  return 1.0 / sum;
}

std::size_t MCL::particleCount() const {
  return particles_.size();
}

} // namespace localization
