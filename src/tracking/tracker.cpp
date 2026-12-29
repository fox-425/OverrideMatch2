#include "tracking/tracker.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include "tracking/mcl.hpp"

extern pros::Distance D1;
extern pros::Distance D2;
extern pros::Distance D3;
extern pros::Distance D4;

using namespace localization;

std::vector<Wall> walls {
  {-70.205,70.205,70.205,70.205}, // top
  {70.205,70.205,-70.205,70.205}, // right
  {-70.205,70.205,-70.205,-70.205}, // bottom
  {-70.205,-70.205,-70.205,70.205} // left
};

std::array<RangeSensor, 4> sensors = {{
  {0, 5, 0.0},          // Front D1
  {0, -5, M_PI},        // Back D2
  {5, 0, -M_PI / 2.0},  // Right D3
  {-5, 0, M_PI / 2.0}   // Left D4
}};

MCLConfig config;
MCL mcl(140.41, 140.41, walls, sensors, config);

namespace Tracker {
  void initialize() {
    Pose startPose(72, 18, 0);
    mcl.resetGaussian(startPose, 2.0); // generate starting particles around start pose with 2 std
    // mcl.resetUniform(0); // use if starting location is unknown
    const double odometryToField = 0; // angle offset if odom is bad
    
    while (true) {
      // predict -> get est dx and dy from odom
      Odom::update();

      auto ranges = RangeReadings::fromMillimeters({
        D1.get(),
        D2.get(),
        D3.get(),
        D4.get()
      });

      mcl.updateFromOdometry(
        Odom::dPose(0),
        Odom::dPose(1),
        Odom::pRads,
        odometryToField,
        ranges
      );
      Pose pose = mcl.estimate();

      // get covariance
      // EKF::update(Odom::dPose(0), Odom::dPose(1), Odom::dPose(2));
      // EKF::updateRead(imu.get_rotation() * M_PI / 180.0);

      // set pose values
      // x += EKF::dPose(0);
      // y += EKF::dPose(1);
      // rot += EKF::dPose(2);

      // x += Odom::dPose(0);
      // y += Odom::dPose(1);
      x = pose.x;
      y = pose.y;
      rot = pose.theta;

      pros::delay(10);
    }
  }

  void setPos(double x, double y, double rot) {
    Odom::resetPos();
    Tracker::x = x;
    Tracker::y = y;
    Tracker::rot = rot;
  }

  void distReset(bool useD1, bool useD2, bool useD3, bool useD4) {
    constexpr double field_size = 140.41;
    constexpr double half_field = field_size / 2.0;
    constexpr double inches_per_mm = 1.0 / 25.4;
    constexpr double sensor_limit_mm = 2000.0;
    constexpr double direction_epsilon = 1e-9;
    constexpr double corner_tolerance = 0.5;

    constexpr double d1_offset_x = 0.0;
    constexpr double d1_offset_y = 5.5;
    constexpr double d2_offset_x = 0.0;
    constexpr double d2_offset_y = -5.5;
    constexpr double d3_offset_x = 5.5;
    constexpr double d3_offset_y = 0.0;
    constexpr double d4_offset_x = -5.5;
    constexpr double d4_offset_y = 0.0;

    struct SensorReading {
      double offset_x;
      double offset_y;
      double direction_x;
      double direction_y;
      std::int32_t distance_mm;
      bool enabled;
    };

    const std::array<SensorReading, 4> sensors{{
      {d1_offset_x, d1_offset_y, 0.0, 1.0, useD1 ? D1.get_distance() : 0, useD1},
      {d2_offset_x, d2_offset_y, 0.0, -1.0, useD2 ? D2.get_distance() : 0, useD2},
      {d3_offset_x, d3_offset_y, 1.0, 0.0, useD3 ? D3.get_distance() : 0, useD3},
      {d4_offset_x, d4_offset_y, -1.0, 0.0, useD4 ? D4.get_distance() : 0, useD4}
    }};

    const double pose_x = x;
    const double pose_y = y;
    const double pose_rot = rot;
    const double heading = Odom::pRads - pose_rot;
    if (!std::isfinite(pose_x) || !std::isfinite(pose_y) || !std::isfinite(heading)) {
      pros::screen::print(pros::E_TEXT_SMALL, 11, "Distance reset: invalid pose");
      return;
    }

    const double cosine = std::cos(heading);
    const double sine = std::sin(heading);
    double x_sum = 0.0;
    double y_sum = 0.0;
    std::size_t x_count = 0;
    std::size_t y_count = 0;

    for (const SensorReading& sensor : sensors) {
      if (!sensor.enabled || sensor.distance_mm <= 0 || sensor.distance_mm > sensor_limit_mm) {
        continue;
      }

      const double distance = sensor.distance_mm * inches_per_mm;
      const double offset_x = sensor.offset_x * cosine + sensor.offset_y * sine;
      const double offset_y = -sensor.offset_x * sine + sensor.offset_y * cosine;
      const double direction_x = sensor.direction_x * cosine + sensor.direction_y * sine;
      const double direction_y = -sensor.direction_x * sine + sensor.direction_y * cosine;
      const double sensor_x = pose_x + offset_x;
      const double sensor_y = pose_y + offset_y;

      double distance_to_x_wall = std::numeric_limits<double>::infinity();
      double x_wall = 0.0;
      if (direction_x > direction_epsilon) {
        x_wall = half_field;
        distance_to_x_wall = (x_wall - sensor_x) / direction_x;
      } else if (direction_x < -direction_epsilon) {
        x_wall = -half_field;
        distance_to_x_wall = (x_wall - sensor_x) / direction_x;
      }

      double distance_to_y_wall = std::numeric_limits<double>::infinity();
      double y_wall = 0.0;
      if (direction_y > direction_epsilon) {
        y_wall = 0.0;
        distance_to_y_wall = (y_wall - sensor_y) / direction_y;
      } else if (direction_y < -direction_epsilon) {
        y_wall = -field_size;
        distance_to_y_wall = (y_wall - sensor_y) / direction_y;
      }

      if (distance_to_x_wall < 0.0) {
        distance_to_x_wall = std::numeric_limits<double>::infinity();
      }
      if (distance_to_y_wall < 0.0) {
        distance_to_y_wall = std::numeric_limits<double>::infinity();
      }

      const double x_estimate = x_wall - offset_x - distance * direction_x;
      const double y_estimate = y_wall - offset_y - distance * direction_y;
      const bool hits_x_wall = std::isfinite(distance_to_x_wall);
      const bool hits_y_wall = std::isfinite(distance_to_y_wall);

      if (hits_x_wall && hits_y_wall
          && std::abs(distance_to_x_wall - distance_to_y_wall) <= corner_tolerance) {
        x_sum += x_estimate;
        y_sum += y_estimate;
        ++x_count;
        ++y_count;
      } else if (distance_to_x_wall < distance_to_y_wall) {
        x_sum += x_estimate;
        ++x_count;
      } else if (hits_y_wall) {
        y_sum += y_estimate;
        ++y_count;
      }
    }

    if (x_count == 0 || y_count == 0) {
      pros::screen::print(pros::E_TEXT_SMALL, 11, "Distance reset: need wall readings");
      return;
    }

    const double new_x = std::clamp(x_sum / static_cast<double>(x_count), -half_field, half_field);
    const double new_y = std::clamp(y_sum / static_cast<double>(y_count), -field_size, 0.0);
    setPos(new_x, new_y, pose_rot);
  }
}