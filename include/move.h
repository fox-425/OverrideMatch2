#pragma once

#include <cstdint>

namespace Move {
  struct Options {
    std::uint32_t timeout_ms = 2500;
    float max_power = 127.0f;
  };

  enum class Result {
    reached,
    timed_out,
    pose_unavailable,
    invalid_target
  };

  // Position is in field inches; heading is unwrapped degrees clockwise from +Y.
  double getX();
  double getY();
  double getRotation();

  // These calls block and own the drivetrain for the duration of the move.
  Result moveToPoint(double x, double y, const Options& options = {});
  // Both theta arguments are degrees: 0 is +Y, increasing clockwise.
  Result moveToPose(double x, double y, double theta, const Options& options = {});
  Result turnToHeading(double theta, const Options& options = {});
}
