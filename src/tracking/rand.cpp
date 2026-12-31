#include "tracking/rand.h"

namespace randNum {
  float getUni() {
    std::uint32_t x = rng_state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state_ = x;
    constexpr float mult = 1.0 / 4294967296.0;
    return (static_cast<float>(x >> 8) + 0.5f) * (1.0f / 16777216.0f);
  }

  void setNorm() {
    constexpr float mult = 2.0*M_PI;
    const float radius = std::sqrt(-2.0 * std::log(getUni()));
    const float angle = mult * getUni();
    float s, c;
    __builtin_sincosf(angle, &s, &c);
    nums = vmul_n_f32((float32x2_t){s, c}, radius);
  }

  float getNorm() {
    if (start) {setNorm();start = false;}
    if (n2B) {
      float out = vget_lane_f32(nums, 1);
      setNorm();
      n2B = false;
      return out;
    }
    n2B = true;
    return vget_lane_f32(nums, 0);
  }
  float getNorm(float mean, float std) {return mean + std*getNorm();}
};