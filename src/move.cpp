#include "move.h"
#include "drive.h"
#include "odom.h"
#include "pid.h"

/*
#include "config.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
*/

namespace Move {
  /*
  // HoloLib movement design reference. This draft uses the project's PID,
  // drive mixer, and localization pose convention.
  // https://github.com/calhighrobotics/HoloLib/blob/ec59af61f62c9bbfc7e0c0f5f26edd171b88a885/src/motions/move_to_pose.cpp
  // https://github.com/calhighrobotics/HoloLib/blob/ec59af61f62c9bbfc7e0c0f5f26edd171b88a885/src/motions/turn_to_heading.cpp
  namespace {

  constexpr double pi = 3.14159265358979323846;
  constexpr double degrees_per_radian = 180.0 / pi;
  constexpr std::uint32_t settle_ms = 100;

  enum class Motion { point, pose, turn };

  struct BrakeOnExit {
    ~BrakeOnExit() { Drive::brake(); }
  };

  bool validPose(const localization::Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
  }

  void sendDrive(double field_x, double field_y, double ccw, double heading, double limit) {
    // Cap translation by vector length so diagonal motion keeps its direction.
    const double speed = std::hypot(field_x, field_y);
    if (speed > limit) {
      field_x *= limit / speed;
      field_y *= limit / speed;
    }

    // Rotate the field commands into the robot frame. Drive uses a
    // clockwise turn command and wheel order M1, M2, M3, M4.
    const double cosine = std::cos(heading);
    const double sine = std::sin(heading);
    const double right = field_x * cosine + field_y * sine;
    const double forward = field_y * cosine - field_x * sine;
    const double clockwise = -std::clamp(ccw, -limit, limit);
    const std::array<double, 4> wheels{
      forward + right + clockwise,
      forward - right - clockwise,
      forward - right + clockwise,
      forward + right - clockwise
    };

    // Scale all four wheels together when translation and rotation saturate.
    const double peak = std::max({
      std::abs(wheels[0]), std::abs(wheels[1]), std::abs(wheels[2]), std::abs(wheels[3])
    });
    const double wheel_scale = peak > limit ? limit / peak : 1.0;
    const double millivolts = wheel_scale * Config::DRIVE_MAX_VOLTAGE / MOVE_MAX_OUTPUT;
    Drive::mv(
      static_cast<float>(wheels[0] * millivolts),
      static_cast<float>(wheels[1] * millivolts),
      static_cast<float>(wheels[2] * millivolts),
      static_cast<float>(wheels[3] * millivolts)
    );
  }

  Result runMotion(
    Motion motion,
    const localization::Pose& target,
    const PoseReader& read_pose,
    const Options& options
  ) {
    const BrakeOnExit brake_on_exit;
    if (!validPose(target) || !std::isfinite(options.max_power)
        || options.max_power <= 0.0f || options.timeout_ms == 0) {
      return Result::invalid_target;
    }

    const std::uint32_t started = pros::millis();
    localization::Pose current{};
    if (!read_pose || !read_pose(current) || !validPose(current)) {
      return Result::pose_unavailable;
    }

    // Choose the nearest continuous target once, leaving the measured
    // heading unwrapped through the whole move.
    const double goal_theta = motion == Motion::point
      ? current.theta
      : current.theta + std::remainder(target.theta - current.theta, 2.0 * pi);
    const double limit = std::min<double>(options.max_power, MOVE_MAX_OUTPUT);

    // Use the existing PID tunings. Translation errors are inches and
    // the turn controller uses degrees.
    const float move_kp = static_cast<float>(MOVE_KP);
    const float move_ki = static_cast<float>(MOVE_KI);
    const float move_kd = static_cast<float>(MOVE_KD);
    PID x_pid(0.0f, move_kp, move_ki, move_kd, false);
    PID y_pid(0.0f, move_kp, move_ki, move_kd, false);
    PID turn_pid(
      0.0f, static_cast<float>(TURN_KP), static_cast<float>(TURN_KI),
      static_cast<float>(TURN_KD), false
    );
    std::optional<std::uint32_t> settled_since;
    const bool translate = motion != Motion::turn;

    for (;;) {
      const std::uint32_t now = pros::millis();
      if (now - started >= options.timeout_ms) {
        return Result::timed_out;
      }

      const double x_error = translate ? target.x - current.x : 0.0;
      const double y_error = translate ? target.y - current.y : 0.0;
      const double turn_error = (goal_theta - current.theta) * degrees_per_radian;
      const double max_error = std::numeric_limits<float>::max();
      if (!std::isfinite(x_error) || !std::isfinite(y_error) || !std::isfinite(turn_error)
          || std::max({std::abs(x_error), std::abs(y_error), std::abs(turn_error)}) > max_error) {
        return Result::invalid_target;
      }

      // Require translation and heading to stay within tolerance together.
      if (std::hypot(x_error, y_error) <= MOVE_TOLERANCE
          && std::abs(turn_error) <= TURN_TOLERANCE) {
        if (!settled_since) {
          settled_since = now;
        }
        if (now - *settled_since >= settle_ms) {
          return Result::reached;
        }
      } else {
        settled_since.reset();
      }

      const auto tick = static_cast<std::int32_t>(now);
      const double x = x_pid.update(tick, static_cast<float>(-x_error)).out;
      const double y = y_pid.update(tick, static_cast<float>(-y_error)).out;
      const double ccw = turn_pid.update(tick, static_cast<float>(-turn_error)).out;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(ccw)) {
        return Result::invalid_target;
      }
      sendDrive(x, y, ccw, current.theta, limit);
      pros::delay(MOVE_LOOP_DELAY);

      if (!read_pose(current) || !validPose(current)) {
        return Result::pose_unavailable;
      }
    }
  }

  } // namespace

  Result moveToPoint(double x, double y, const PoseReader& read_pose, const Options& options) {
    return runMotion(Motion::point, {x, y, 0.0}, read_pose, options);
  }

  Result moveToPose(
    double x,
    double y,
    double theta,
    const PoseReader& read_pose,
    const Options& options
  ) {
    return runMotion(Motion::pose, {x, y, theta}, read_pose, options);
  }

  Result turnToHeading(double theta, const PoseReader& read_pose, const Options& options) {
    return runMotion(Motion::turn, {0.0, 0.0, theta}, read_pose, options);
  }
  */

}