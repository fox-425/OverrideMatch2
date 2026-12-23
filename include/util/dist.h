#pragma once

#include "pros/distance.hpp"

struct Dist {
  pros::Distance dist;
  
  // consts
  static constexpr double mmToIn = 1.0/25.4;

  Dist(int port);

  double getIN();
  double getMM();
};