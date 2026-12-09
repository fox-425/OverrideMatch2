#pragma once

#include "main.h"
#include "config.h"

namespace Odom {
  extern pros::Rotation rot1;
  extern pros::Rotation rot2;
  extern pros::Imu imu;
  
  // constants
  inline constexpr double offset1 = 0.0;
  inline constexpr double offset2 = 0.0;
  inline constexpr double sign1 = -45;
  inline constexpr double sign2 = 45;
  inline constexpr double odomDia = 2.75;

  // previous values
  inline int32_t pCDeg1 = 0.0;
  inline int32_t pCDeg2 = 0.0;
  inline double pRads = 0.0;

  // calculated values
  inline constexpr double odomCirc = Config::ODOM_DIAMETER * M_PI;
  inline Eigen::Vector3d dPose(0,0,0);
  inline Eigen::Vector2d dPos1(0,0);
  inline Eigen::Vector2d dPos2(0,0);

  void update();
}