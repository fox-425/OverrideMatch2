#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace localization {

/**
 * Field position in inches and continuous heading in radians. At zero
 * heading the robot faces +Y. Counterclockwise rotation is positive.
 */
struct Pose {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

/**
 * Endpoints of a wall segment in field coordinates, measured in inches.
 * Supply the perimeter and any fixed obstacles the sensors can see.
 */
struct Wall {
  double x1, y1, x2, y2;
};

/**
 * Lens position relative to the robot's tracking origin, in inches.
 * Positive X is right and positive Y is forward. The beam angle is measured
 * counterclockwise from forward in radians. Right is -pi/2 and left is pi/2.
 */
struct RangeSensor {
  double x = 0.0;
  double y = 0.0;
  double angle = 0.0;
};

/**
 * Particle count controls CPU and memory use. Range sigma is the distance
 * noise in inches and max range is the furthest usable sensor reading.
 * Translation noise is the position standard deviation per moving update.
 * Resampling can start when the effective count falls below the configured
 * fraction of the full particle set.
 */
struct MCLConfig {
  std::size_t particle_count = 350;
  double range_sigma = 2.0;
  double max_range = 2000.0 / 25.4;
  double translation_noise = 0.35;
  double min_effective_fraction = 0.5;
};

/**
 * Four sensor distances in inches in the project's front D1, back D2,
 * right D3, left D4 order. A zero entry marks a missing measurement.
 */
struct RangeReadings {
  std::array<double, 4> distance{{0.0, 0.0, 0.0, 0.0}};

  /**
   * Convert the four PROS Distance::get() readings from millimeters to
   * inches. Use zero for no detection or a device error.
   */
  static RangeReadings fromMillimeters(const std::array<std::int32_t, 4>& readings);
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
 * order. In the current project, the D1 through D4 port constants overlap
 * drive hardware. Confirm the four physical distance ports before starting
 * the tracker.
 *
 * @code{.cpp}
 * // At a known starting pose with a valid odometry sample.
 * filter.resetGaussian(startPose, positionSd);
 * const double odometryToField = startPose.theta + Odom::pRads;
 *
 * // After Odom::update(), with the four configured sensors.
 * const auto ranges = localization::RangeReadings::fromMillimeters({
 *   front.get(), back.get(), right.get(), left.get()
 * });
 * filter.updateFromOdometry(
 *   Odom::dPose(0), Odom::dPose(1), Odom::pRads, odometryToField, ranges
 * );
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
    double field_width,
    double field_height,
    const std::vector<Wall>& walls,
    const std::array<RangeSensor, 4>& sensors,
    const MCLConfig& config = MCLConfig()
  );

  /**
   * Spread X/Y across the whole field at a known heading.
   */
  void resetUniform(double theta = 0.0);

  /**
   * Spread X/Y near a known pose with the given standard deviation in
   * inches. All particles share the pose heading.
   */
  void resetGaussian(const Pose& mean, double position_sd);

  /**
   * Apply one sample with field-relative X/Y increments in inches and a
   * continuous, field-aligned heading in radians. Heading is stored as
   * supplied, including values beyond a full revolution in either
   * direction. Returns false for nonfinite motion or heading inputs.
   */
  bool update(double dX, double dY, double theta, const RangeReadings& readings);

  /**
   * Apply the same odometry sample's X/Y in inches and continuous clockwise
   * rotation in radians. odometry_to_field is the fixed counterclockwise
   * angle between the odometry and MCL frames in radians. The returned
   * heading from estimate() stays continuous across full turns.
   */
  bool updateFromOdometry(
    double odom_dx,
    double odom_dy,
    double clockwise_rotation,
    double odometry_to_field,
    const RangeReadings& readings
  );

  /**
   * For callers that supply separate motion and range updates, apply
   * robot-relative X/Y motion using the midpoint heading. The signed
   * rotation increment is in radians and accumulates without wrapping.
   */
  void predict(double local_dx, double local_dy, double dtheta);

  /**
   * Apply the four ranges to the current particle positions and heading.
   * Nonfinite, nonpositive and out-of-range measurements are skipped.
   */
  void update(const RangeReadings& readings);

  /**
   * Return the weighted pose before resampling. The effective sample size
   * describes the weights currently held by the particle set.
   */
  Pose estimate() const;
  double effectiveSampleSize() const;
  std::size_t particleCount() const;

private:
struct Particle {
    double x = 0.0;
    double y = 0.0;
    double weight = 1.0;
  };

  double width_;
  double height_;
  std::vector<Wall> walls_;
  std::array<RangeSensor, 4> sensors_;
  MCLConfig cfg_;
  std::vector<Particle> particles_;
  std::vector<Particle> next_;
  std::uint32_t rng_state_ = 0xA341316Cu;
  double heading_ = 0.0;
  Pose estimate_{};
  double fast_likelihood_ = 0.0;
  double slow_likelihood_ = 0.0;

  double uniform01();
  double gaussian();
  void clampToField(Particle& particle) const;
  void resetWeights(double theta);
  void predictField(double dx, double dy, double theta);
  double raycast(double x, double y, double ray_x, double ray_y) const;
  void resample(double likelihood_ratio);
  Pose weightedMean() const;
};

} // namespace localization
