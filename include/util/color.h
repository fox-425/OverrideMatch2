#pragma once

#include "pros/optical.hpp"
#include "config.h"

struct Color {
  pros::Optical opt;

  // consts
  static constexpr uint8_t COLOR_N = 0;
  static constexpr uint8_t COLOR_R = 1;
  static constexpr uint8_t COLOR_Y = 2;
  static constexpr uint8_t COLOR_B = 3;
  static constexpr uint8_t TARCOLOR = COLOR_B;

  Color();

  uint8_t getColor();
};