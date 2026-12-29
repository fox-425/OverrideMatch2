
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "tracking/rand.h"

namespace localization {

/**
 * Field position in inches and continuous heading in radians. At zero
 * heading the robot faces +Y. Counterclockwise rotation is positive.
 */
struct Pose {
  float x = 0.0f;
  float y = 0.0f;
  float theta = 0.0f;
};

/**
 * Endpoints of a wall segment in field coordinates, measured in inches.
 * Supply the perimeter and any fixed obstacles the sensors can see.
 */
struct Wall {
  float x1, y1, x2, y2;
};

/**
 * Lens position relative to the robot's tracking origin, in inches.
 * Positive X is right and positive Y is forward. The beam angle is measured
 * counterclockwise from forward in radians. Right is -pi/2 and left is pi/2.
 */
struct RangeSensor {
  float x = 0.0f;
  float y = 0.0f;
  float angle = 0.0f;
};

/**
 * Particle count controls CPU and memory use. Range sigma is the distance
 * noise in inches and max range is the furthest usable sensor reading.
 * Translation noise is the position standard deviation per moving update.
 * Resampling can start when the effective count falls below the configured
 * fraction of the full particle set.
 */
struct MCLConfig {
  std::size_t particle_count = 500;
  float range_sigma = 2.0f;
  float max_range = 2000.0f / 25.4f;
  float translation_noise = 0.35f;
  float min_effective_fraction = 0.5f;
};

/**
 * Four sensor distances in inches in the project's front D1, back D2,
 * right D3, left D4 order. A zero entry marks a missing measurement.
 */
struct RangeReadings {
  std::array<float, 4> distance{{0.0f, 0.0f, 0.0f, 0.0f}};

  /**
   * Convert the four PROS Distance::get() readings from millimeters to
   * inches. Use zero for no detection or a device error.
   */
  static RangeReadings fromMillimeters(
      const std::array<std::int32_t, 4>& readings
  );
};

/**
 * Monte Carlo localization for X/Y with a shared heading from one IMU.
 * The filter moves its candidate positions by odometry, weights them by
 * how closely their predicted wall distances match the measured distances,
 * and resamples when the weights concentrate or sensor agreement drops.
 *
 * Odom::update() produces X/Y increments in inches in its own field
 * frame and stores the same sample's continuous clockwise IMU rotation
 * in Odom::pRads. At the starting pose, record the counterclockwise
 * offset from that frame to the filter's field frame. Use the same offset
 * for both X/Y and heading on each update.
 *
 * Use four configured distance sensor objects in front, back, right, left
 * order. Confirm the four physical distance ports before starting the tracker.
 *
 * @code{.cpp}
 * filter.resetGaussian(startPose, positionSd);
 * const float odometryToField = startPose.theta + Odom::pRads;
 *
 * const auto ranges = localization::RangeReadings::fromMillimeters({
 *   front.get(), back.get(), right.get(), left.get()
 * });
 *
 * filter.updateFromOdometry(
 *   Odom::dPose(0), Odom::dPose(1), Odom::pRads, odometryToField, ranges
 * );
 *
 * const localization::Pose pose = filter.estimate();
 * @endcode
 */
class MCL {
public:
  /**
   * Start with uniformly spread X/Y particles in [0, width] by [0, height].
   * The mount order is front D1, back D2, right D3, left D4.
   */
  MCL(
      float field_width,
      float field_height,
      const std::vector<Wall>& walls,
      const std::array<RangeSensor, 4>& sensors,
      const MCLConfig& config = MCLConfig()
  );

  void resetUniform(float theta = 0.0f);

  void resetGaussian(const Pose& mean, float position_sd);

  bool update(
      float dX,
      float dY,
      float theta,
      const RangeReadings& readings
  );

  bool updateFromOdometry(
      float odom_dx,
      float odom_dy,
      float clockwise_rotation,
      float odometry_to_field,
      const RangeReadings& readings
  );

  void predict(float local_dx, float local_dy, float dtheta);

  void update(const RangeReadings& readings);

  Pose estimate() const;
  float effectiveSampleSize() const;
  std::size_t particleCount() const;

private:
  struct Particle {
    float x = 0.0f;
    float y = 0.0f;
    float weight = 1.0f;
  };

  float width_;
  float height_;
  std::vector<Wall> walls_;
  std::array<RangeSensor, 4> sensors_;
  MCLConfig cfg_;
  std::vector<Particle> particles_;
  std::vector<Particle> next_;
  std::uint32_t rng_state_ = 0xA341316Cu;

  float heading_ = 0.0f;
  Pose estimate_{};
  float fast_likelihood_ = 0.0f;
  float slow_likelihood_ = 0.0f;

  void clampToField(Particle& particle) const;
  void resetWeights(float theta);
  void predictField(float dx, float dy, float theta);
  float raycast(float x, float y, float ray_x, float ray_y) const;
  void resample(float likelihood_ratio);
  Pose weightedMean() const;
};

} // namespace localization