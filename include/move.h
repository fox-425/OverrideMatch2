#pragma once

#include "main.h"

/*
#include "mcl.hpp"

#include <cstdint>
#include <functional>
*/

namespace Move {
  /*
  // Read one coherent pose in field inches and continuous CCW radians.
  // Return false until tracking is ready or when a sample is unavailable.
  using PoseReader = std::function<bool(localization::Pose&)>;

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

  // These calls block and own the drivetrain for the duration of the move.
  // Move to a field point while holding the starting heading.
  Result moveToPoint(
    double x,
    double y,
    const PoseReader& read_pose,
    const Options& options = {}
  );

  // Move to a field point while turning toward the given CCW heading.
  Result moveToPose(
    double x,
    double y,
    double theta,
    const PoseReader& read_pose,
    const Options& options = {}
  );

  // Turn in place to the nearest equivalent of the CCW heading in radians.
  Result turnToHeading(
    double theta,
    const PoseReader& read_pose,
    const Options& options = {}
  );
  */
  
}