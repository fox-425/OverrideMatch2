#include "mcl.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace localization {

namespace {
constexpr double PI = 3.14159265358979323846;
constexpr double TWO_PI = 2.0 * PI;
constexpr double EPS = 1e-9;
}

MCL::MCL(double field_width, double field_height,
         const std::vector<Wall>& walls,
         const std::array<RangeSensor, 4>& sensors,
         const MCLConfig& config)
    : width_(field_width), height_(field_height), walls_(walls),
      sensors_(sensors), cfg_(config) {
    if (cfg_.particle_count < 20) cfg_.particle_count = 20;
    particles_.resize(cfg_.particle_count);
    resetUniform();
}

uint32_t MCL::randomUInt() {
    // xorshift32: deterministic, lightweight, no heap allocation.
    uint32_t x = rng_state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state_ = x;
    return x;
}

double MCL::uniform01() {
    return (randomUInt() + 0.5) / 4294967296.0;
}

double MCL::gaussian() {
    // Box-Muller transform.
    const double u1 = std::max(uniform01(), 1e-12);
    const double u2 = uniform01();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(TWO_PI * u2);
}

double MCL::wrapAngle(double a) {
    while (a > PI) a -= TWO_PI;
    while (a < -PI) a += TWO_PI;
    return a;
}

bool MCL::insideField(double x, double y) const {
    return x >= 0.0 && x <= width_ && y >= 0.0 && y <= height_;
}

void MCL::resetUniform() {
    for (auto& p : particles_) {
        p.pose.x = uniform01() * width_;
        p.pose.y = uniform01() * height_;
        p.pose.theta = (uniform01() * TWO_PI) - PI;
        p.weight = 1.0 / particles_.size();
    }
}

void MCL::resetGaussian(const Pose& mean, double pos_sd, double heading_sd) {
    for (auto& p : particles_) {
        p.pose.x = mean.x + gaussian() * pos_sd;
        p.pose.y = mean.y + gaussian() * pos_sd;
        p.pose.theta = wrapAngle(mean.theta + gaussian() * heading_sd);
        p.weight = 1.0 / particles_.size();
        if (!insideField(p.pose.x, p.pose.y)) {
            p.pose.x = std::max(0.0, std::min(width_, p.pose.x));
            p.pose.y = std::max(0.0, std::min(height_, p.pose.y));
        }
    }
}

void MCL::predict(double dx, double dy, double dtheta) {
    for (auto& p : particles_) {
        const double noisy_theta = dtheta + gaussian() * cfg_.rotation_noise;
        const double mid = p.pose.theta + 0.5 * noisy_theta;
        const double noisy_dx = dx + gaussian() * cfg_.translation_noise;
        const double noisy_dy = dy + gaussian() * cfg_.translation_noise;

        // Robot-relative +x right, +y forward; positive heading = left.
        p.pose.x += noisy_dx * std::cos(mid) - noisy_dy * std::sin(mid);
        p.pose.y += noisy_dx * std::sin(mid) + noisy_dy * std::cos(mid);
        p.pose.theta = wrapAngle(p.pose.theta + noisy_theta);

        // Preserve the previous normalized particle weights. The next sensor
        // update will multiply these priors by the new range likelihood.
    }
}

double MCL::raycast(double x, double y, double theta,
                    const RangeSensor& sensor) const {
    // Transform sensor origin and ray direction from robot to field.
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double sx = x + sensor.x * c - sensor.y * s;
    const double sy = y + sensor.x * s + sensor.y * c;

    // Sensor angle convention: 0 forward, +pi/2 left.
    const double a = theta + sensor.angle;
    const double dx = -std::sin(a);
    const double dy =  std::cos(a);

    double nearest = cfg_.max_range;

    // Intersections with each supplied wall segment.
    for (const Wall& w : walls_) {
        const double vx = w.x2 - w.x1;
        const double vy = w.y2 - w.y1;
        const double denom = dx * vy - dy * vx;
        if (std::fabs(denom) < EPS) continue;

        const double qx = w.x1 - sx;
        const double qy = w.y1 - sy;
        const double t = (qx * vy - qy * vx) / denom;
        const double u = (qx * dy - qy * dx) / denom;

        if (t >= 0.0 && u >= 0.0 && u <= 1.0 && t < nearest)
            nearest = t;
    }
    return nearest;
}

double MCL::particleLogLikelihood(const Particle& p,
                                  const RangeReadings& readings) const {
    if (!insideField(p.pose.x, p.pose.y)) return -1e6;

    double log_likelihood = 0.0;
    const double variance = cfg_.range_sigma * cfg_.range_sigma;
    const double normalizer = -0.5 * std::log(TWO_PI * variance);

    for (std::size_t i = 0; i < 4; ++i) {
        const double measured = readings.distance[i];
        if (!(measured > 0.0) || measured > cfg_.max_range) continue;

        const double predicted = raycast(p.pose.x, p.pose.y,
                                         p.pose.theta, sensors_[i]);
        const double error = measured - predicted;
        log_likelihood += normalizer - 0.5 * error * error / variance;
    }
    return log_likelihood;
}

void MCL::normalizeWeights() {
    double max_log = -std::numeric_limits<double>::infinity();
    std::vector<double> logs(particles_.size());

    for (std::size_t i = 0; i < particles_.size(); ++i) {
        logs[i] = std::log(std::max(particles_[i].weight, 1e-300))
                + particleLogLikelihood(particles_[i], RangeReadings{});
        // The actual measurement likelihood is assigned in update(); this
        // branch is not used as a standalone measurement update.
        if (logs[i] > max_log) max_log = logs[i];
    }

    double sum = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        particles_[i].weight = std::exp(logs[i] - max_log);
        sum += particles_[i].weight;
    }
    if (sum <= 0.0) {
        const double w = 1.0 / particles_.size();
        for (auto& p : particles_) p.weight = w;
        return;
    }
    for (auto& p : particles_) p.weight /= sum;
}

void MCL::update(const RangeReadings& readings) {
    std::vector<double> log_weights(particles_.size());
    double max_log = -std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < particles_.size(); ++i) {
        log_weights[i] = std::log(std::max(particles_[i].weight, 1e-300))
                       + particleLogLikelihood(particles_[i], readings);
        if (log_weights[i] > max_log) max_log = log_weights[i];
    }

    double sum = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        particles_[i].weight = std::exp(log_weights[i] - max_log);
        sum += particles_[i].weight;
    }

    if (sum <= 1e-300) {
        const double w = 1.0 / particles_.size();
        for (auto& p : particles_) p.weight = w;
    } else {
        for (auto& p : particles_) p.weight /= sum;
    }

    const double neff = effectiveSampleSize();
    if (neff < cfg_.min_effective_fraction * particles_.size())
        resample();
}

void MCL::resample() {
    std::vector<Particle> next;
    next.resize(particles_.size());

    // Systematic resampling.
    const double step = 1.0 / particles_.size();
    double target = uniform01() * step;
    double cumulative = particles_[0].weight;
    std::size_t index = 0;

    for (std::size_t i = 0; i < next.size(); ++i) {
        const double u = target + i * step;
        while (u > cumulative && index + 1 < particles_.size()) {
            ++index;
            cumulative += particles_[index].weight;
        }
        next[i] = particles_[index];
        next[i].weight = step;
    }

    // Random particle injection helps recover after kidnapping / bad lock.
    const std::size_t inject = static_cast<std::size_t>(
        cfg_.random_injection * next.size());
    for (std::size_t i = 0; i < inject; ++i) {
        const std::size_t j = static_cast<std::size_t>(uniform01() * next.size());
        next[j].pose.x = uniform01() * width_;
        next[j].pose.y = uniform01() * height_;
        next[j].pose.theta = uniform01() * TWO_PI - PI;
    }
    particles_.swap(next);
}

Pose MCL::weightedMean() const {
    Pose out{};
    double sin_sum = 0.0;
    double cos_sum = 0.0;
    for (const auto& p : particles_) {
        out.x += p.weight * p.pose.x;
        out.y += p.weight * p.pose.y;
        sin_sum += p.weight * std::sin(p.pose.theta);
        cos_sum += p.weight * std::cos(p.pose.theta);
    }
    out.theta = std::atan2(sin_sum, cos_sum);
    return out;
}

Pose MCL::estimate() const {
    return weightedMean();
}

double MCL::effectiveSampleSize() const {
    double sum_sq = 0.0;
    for (const auto& p : particles_) sum_sq += p.weight * p.weight;
    return sum_sq > 0.0 ? 1.0 / sum_sq : 0.0;
}

std::size_t MCL::particleCount() const {
    return particles_.size();
}

} // namespace localization
