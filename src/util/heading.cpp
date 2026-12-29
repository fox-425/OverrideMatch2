#include "util/heading.h"

#include <cmath>

Heading::Heading(int port):imu(port){}

double Heading::getRot(bool rads) {
  constexpr double mult = M_PI/180.0;
  if (rads) {return imu.get_rotation()*mult;}
  return imu.get_rotation();
}

bool Heading::is_installed() {return imu.is_installed();}
int32_t Heading::reset(bool blocking) {return imu.reset(blocking);}
bool Heading::is_calibrating() {return imu.is_calibrating();}
int32_t Heading::set_rotation(double rot) {return imu.set_rotation(rot);}