#include "move.h"

#include "config.h"
#include "motion/drive.h"
#include "tracking/odom.h"
#include "pid.h"
#include "tracking/tracker.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

extern Drive chassis;

namespace Move {
  namespace {

  constexpr double pi = M_PI;
  constexpr double degrees_per_radian = 180.0 / pi;
  constexpr double radians_per_degree = pi / 180.0;
  constexpr std::uint32_t settle_ms = 100;

  enum class Motion { point, pose, turn };

  struct Pose {
    double x;
    double y;
    double theta;
  };

  struct BrakeOnExit {
    ~BrakeOnExit() { chassis.brake(); }
  };

  Pose currentPose() {
    return {getX(), getY(), -getRotation() * radians_per_degree};
  }

  bool validPose(const Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
  }

  void sendDrive(double field_x, double field_y, double ccw, double heading, double limit) {
    const double speed = std::hypot(field_x, field_y);
    if (speed > limit) {
      field_x *= limit / speed;
      field_y *= limit / speed;
    }

    const double cosine = std::cos(heading);
    const double sine = std::sin(heading);
    const double right = field_x * cosine + field_y * sine;
    const double forward = field_y * cosine - field_x * sine;
    const double clockwise = -std::clamp(ccw, -limit, limit);

    std::array<double, 4> wheels{
      forward + right + clockwise,
      forward - right - clockwise,
      forward + right - clockwise,
      forward - right + clockwise
    };
    const double peak = std::max({
      std::abs(wheels[0]), std::abs(wheels[1]),
      std::abs(wheels[2]), std::abs(wheels[3])
    });
    if (peak > limit) {
      const double scale = limit / peak;
      for (double& wheel : wheels) {
        wheel *= scale;
      }
    }

    const double millivolts_per_power = static_cast<double>(Config::DRIVE_MAX_VOLTAGE) / MOVE_MAX_OUTPUT;
    chassis.mv(
      static_cast<float>(wheels[0] * millivolts_per_power),
      static_cast<float>(wheels[1] * millivolts_per_power),
      static_cast<float>(wheels[2] * millivolts_per_power),
      static_cast<float>(wheels[3] * millivolts_per_power)
    );
  }

  Result runMotion(Motion motion, const Pose& target, const Options& options) {
    const BrakeOnExit brake_on_exit;
    if (!validPose(target) || !std::isfinite(options.max_power)
        || options.max_power <= 0.0f || options.timeout_ms == 0) {
      return Result::invalid_target;
    }

    const std::uint32_t started = pros::millis();
    Pose current = currentPose();
    if (!validPose(current)) {
      return Result::pose_unavailable;
    }

    const double goal_theta = motion == Motion::point
      ? current.theta
      : current.theta + std::remainder(target.theta - current.theta, 2.0 * pi);
    const double limit = std::min<double>(options.max_power, MOVE_MAX_OUTPUT);

    PID x_pid(
      0.0f, static_cast<float>(MOVE_KP), static_cast<float>(MOVE_KI),
      static_cast<float>(MOVE_KD), false
    );
    PID y_pid(
      0.0f, static_cast<float>(MOVE_KP), static_cast<float>(MOVE_KI),
      static_cast<float>(MOVE_KD), false
    );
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

      current = currentPose();
      if (!validPose(current)) {
        return Result::pose_unavailable;
      }
    }
  }

  } // namespace

  double getX() {
    return Tracker::x;
  }

  double getY() {
    return Tracker::y;
  }

  double getRotation() {
    // Odom stores clockwise IMU rotation; headings use clockwise compass degrees.
    return -(Tracker::rot - Odom::pRads) * degrees_per_radian;
  }

  Result moveToPoint(double x, double y, const Options& options) {
    return runMotion(Motion::point, {x, y, 0.0}, options);
  }

  Result moveToPose(double x, double y, double theta, const Options& options) {
    return runMotion(Motion::pose, {x, y, -theta * radians_per_degree}, options);
  }

  Result turnToHeading(double theta, const Options& options) {
    return runMotion(Motion::turn, {0.0, 0.0, -theta * radians_per_degree}, options);
  }

}
