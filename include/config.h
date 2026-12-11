
#pragma once

#include "main.h"
#include <cmath>

namespace Config {
  // ==========================================
  // PORT CONFIGURATION
  // ==========================================

  inline constexpr int M1_PORT = 1;  // Front left
  inline constexpr int M2_PORT = 2;  // Front right
  inline constexpr int M3_PORT = 3;  // Back left
  inline constexpr int M4_PORT = 4;  // Back right

  inline constexpr int IMU_PORT = 5;

  inline constexpr int ROT1_PORT = 6;
  inline constexpr int ROT2_PORT = 7;

  inline constexpr int D1_PORT = 8;  // Front
  inline constexpr int D2_PORT = 9;  // Back
  inline constexpr int D3_PORT = 10; // Right
  inline constexpr int D4_PORT = 11; // Left

  // ==========================================
  // DRIVETRAIN
  // ==========================================

  inline constexpr double WHEEL_DIAMETER = 2.75;
  inline constexpr double WHEEL_RATIO = 1.0;

  inline constexpr int DRIVE_MAX_VOLTAGE = 12000;

  // ==========================================
  // ODOMETRY
  // ==========================================

  inline constexpr double ODOM_DIAMETER = 2.0;

  // Wheel directions relative to forward.
  // Wheel 1 measures +45 degrees.
  // Wheel 2 measures -45 degrees.

  #define ODOM_ANGLE_1 (M_PI / 4.0)
  #define ODOM_ANGLE_2 (-M_PI / 4.0)

  // Rotational offsets in inches per radian.
  //
  // Determine these experimentally by spinning
  // the robot in place.
  //
  // Corrected distance:
  // ds = measured distance - offset * dTheta

  #define ODOM_OFFSET_1 0.0
  #define ODOM_OFFSET_2 0.0

  // Set to -1 if your IMU direction is reversed.
  #define IMU_SIGN 1.0

  // ==========================================
  // DISTANCE SENSOR POSITIONS
  // ==========================================

  // Robot coordinate system:
  // +X = right
  // +Y = forward
  //
  // Positions are measured from robot center.

  #define SENSOR_FRONT_X 0.0
  #define SENSOR_FRONT_Y 5.5

  #define SENSOR_BACK_X 0.0
  #define SENSOR_BACK_Y -5.5

  #define SENSOR_RIGHT_X 5.5
  #define SENSOR_RIGHT_Y 0.0

  #define SENSOR_LEFT_X -5.5
  #define SENSOR_LEFT_Y 0.0

  // ==========================================
  // PID CONSTANTS
  // ==========================================

  // Translation PID
  #define MOVE_KP 12.5
  #define MOVE_KI 0.0
  #define MOVE_KD 25.0

  // Heading PID
  #define TURN_KP 2.25
  #define TURN_KI 0.0
  #define TURN_KD 7.0

  // ==========================================
  // MOVEMENT SETTINGS
  // ==========================================

  #define MOVE_TOLERANCE 0.5
  #define TURN_TOLERANCE 1.0

  #define MOVE_MIN_OUTPUT 0
  #define MOVE_MAX_OUTPUT 127

  #define MOVE_SLEW 5.0

  #define MOVE_LOOP_DELAY 10

  // ==========================================
  // FIELD
  // ==========================================

  #define FIELD_SIZE 140.41
}