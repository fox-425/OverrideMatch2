#pragma once

#include "ekf.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace localization {

struct Wall {
    // Field-coordinate line segment, inches.
    double x1, y1, x2, y2;
};

struct RangeSensor {
    // Sensor origin relative to robot center: +x right, +y forward.
    double x = 0.0;
    double y = 0.0;
    // Sensor ray direction relative to robot: 0 = forward,
    // +pi/2 = left, -pi/2 = right, pi = backward.
    double angle = 0.0;
};

struct MCLConfig {
    std::size_t particle_count = 350;
    double range_sigma = 2.0;          // inches
    double max_range = 120.0;          // inches
    double translation_noise = 0.35;   // inches per update
    double rotation_noise = 0.012;     // radians per update
    double random_injection = 0.02;    // fraction replaced after resampling
    double min_effective_fraction = 0.55;
};

struct RangeReadings {
    // Order: front D1, back D2, right D3, left D4. Inches.
    std::array<double, 4> distance{{-1.0, -1.0, -1.0, -1.0}};
};

class MCL {
public:
    MCL(double field_width, double field_height,
        const std::vector<Wall>& walls,
        const std::array<RangeSensor, 4>& sensors,
        const MCLConfig& config = MCLConfig());

    void resetUniform();
    void resetGaussian(const Pose& mean, double position_sd,
                       double heading_sd);

    // Apply robot-relative odometry increment, same axes as EKF::predict.
    void predict(double local_dx, double local_dy, double dtheta);

    // Incorporate front/back/right/left range measurements.
    // Invalid values (<=0 or >max_range) are ignored.
    void update(const RangeReadings& readings);

    Pose estimate() const;
    double effectiveSampleSize() const;
    std::size_t particleCount() const;

private:
    struct Particle {
        Pose pose;
        double weight = 1.0;
    };

    double width_;
    double height_;
    std::vector<Wall> walls_;
    std::array<RangeSensor, 4> sensors_;
    MCLConfig cfg_;
    std::vector<Particle> particles_;
    uint32_t rng_state_ = 0xA341316Cu;

    uint32_t randomUInt();
    double uniform01();
    double gaussian();
    static double wrapAngle(double angle);

    bool insideField(double x, double y) const;
    double raycast(double x, double y, double theta,
                   const RangeSensor& sensor) const;
    double particleLogLikelihood(const Particle& p,
                                const RangeReadings& readings) const;
    void normalizeWeights();
    void resample();
    Pose weightedMean() const;
};

} // namespace localization
