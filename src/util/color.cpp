#include "util/color.h"

Color::Color():
  opt(portOPT)
{}

uint8_t Color::getColor() {
  pros::c::optical_rgb_s_t rgb = opt.get_rgb();
  double mult = 1.0/(rgb.red + rgb.green + rgb.blue);
  double r = rgb.red * mult;
  double g = rgb.green * mult;
  double b = rgb.blue * mult;
  if (b > 0.4) {return COLOR_B;}
  else if (r > 0.4) {return (g > 0.3) ? COLOR_Y : COLOR_R;}
  return COLOR_N; // no color
}