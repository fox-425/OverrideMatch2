#pragma once

#include <cstdint>
#include <cmath>
#include "arm_neon.h"

namespace randNum {
  inline std::uint32_t rng_state_ = 1;
  inline float32x2_t nums;
  inline bool n2B = false;
  inline bool start = true;

  float getUni();

  void setNorm();
  float getNorm();
  float getNorm(float mean, float std);
};