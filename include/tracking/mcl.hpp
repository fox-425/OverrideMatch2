#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "tracking/rand.h"

/**
 * Field position in inches and continuous heading in radians.
 * At zero heading the robot faces +Y.
 * Clockwise rotation is positive.
 */
struct Pose {
  float x = 0.0f;
  float y = 0.0f;
};

struct Wall {
  float x1, y1, x2, y2;
};

struct RangeSensor {
  float x = 0.0f;
  float y = 0.0f;
  float angle = 0.0f;
};

struct MCLConfig {
  std::size_t particle_count = 500;
  float range_sigma = 2.0f;
  float max_range = 2000.0f / 25.4f;
  float translation_noise = 0.1f;
  float min_effective_fraction = 0.5f;
};

struct RangeReadings {
  std::array<float, 4> distance{{0.0f, 0.0f, 0.0f, 0.0f}};
  static RangeReadings fromMillimeters(const std::array<std::int32_t, 4>& readings);
  static RangeReadings in(const std::array<float, 4>& readings);
};

struct MCL {
  MCL(
    float min_x,
    float max_x,
    float min_y,
    float max_y,
    const std::vector<Wall>& walls,
    const std::array<RangeSensor, 4>& sensors,
    const MCLConfig& config = MCLConfig()
  );

  void resetUniform();
  void resetGaussian(const Pose& mean, float position_sd);

  bool update(float dX, float dY, float heading, const RangeReadings& readings);
  bool updateFromOdometry(float dx, float dy, float heading, const RangeReadings& readings);
  void update(const RangeReadings& readings, float heading);

  Pose estimate() const;
  float effectiveSampleSize() const;
  std::size_t particleCount() const;

  struct Particles {
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> weight;

    void resize(std::size_t count) {
      x.resize(count);
      y.resize(count);
      weight.resize(count);
    }

    std::size_t size() const {return weight.size();}

    void swap(Particles& other) {
      x.swap(other.x);
      y.swap(other.y);
      weight.swap(other.weight);
    }
  };

  struct Observation {
    float offset_x;
    float offset_y;
    float ray_x;
    float ray_y;
    float distance;
  };

  float min_x_;
  float max_x_;
  float min_y_;
  float max_y_;

  std::vector<Wall> walls_;
  std::array<RangeSensor, 4> sensors_;
  MCLConfig cfg_;

  Particles particles_;
  Particles next_;

  Pose estimate_{};

  float fast_likelihood_ = 0.0f;
  float slow_likelihood_ = 0.0f;

  void clampToField(std::size_t i);
  void resetWeights();
  void predictField(float dx, float dy);

  float raycast(
    float x,
    float y,
    float ray_x,
    float ray_y
  ) const;

  void resample(float likelihood_ratio);
  Pose weightedMean() const;
};