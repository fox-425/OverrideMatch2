#include "tracking/odom.h"
#include "util/heading.h"

extern pros::Rotation R1;
extern pros::Rotation R2;
extern Heading imu;

namespace Odom {
  static double degToIn(double d_deg) {
    constexpr double mult = odomCirc / 360.0;
    return d_deg * mult;
  }
  static double getRad() {return imu.getRot(true);}

  void update() {
    double rads = getRad();
    double cDeg1 = R1.get_position();
    double cDeg2 = R2.get_position();
    double dDist1 = degToIn((double)(cDeg1 - pCDeg1) / 100.0);
    double dDist2 = degToIn((double)(cDeg2 - pCDeg2) / 100.0);
    dPose(2) = rads - pRads;

    auto distToLocal = [](double dist) {return dist/std::numbers::sqrt2;};
    auto getSecant = [&](double dist, double offset) {
      if (std::fabs(dPose(2)) < 1e-6) {return dist;}
      return 2.0 * std::sin(dPose(2) / 2.0) * (dist / dPose(2) + offset);
    };
    std::pair<double, double> dLocal = std::pair<double, double>(0, 0);
    std::pair<double, double> dLocal1 = std::pair<double, double>(0, 0);
    std::pair<double, double> dLocal2 = std::pair<double, double>(0, 0);

    double c1 = getSecant(dDist1, offset1);
    double c2 = getSecant(dDist2, offset2);
    dLocal1.first = -distToLocal(c1);
    dLocal1.second =  distToLocal(c1);
    dLocal2.first =  distToLocal(c2);
    dLocal2.second =  distToLocal(c2);
    dLocal.first = dLocal2.first + dLocal1.first;
    dLocal.second = dLocal2.second + dLocal1.second;

    auto localToGlobal = [](double x, double y, double rads, double dRads) {
      double mag = std::sqrt(x*x+y*y);
      double rads2 = (fabs(x) < 1e-6 && fabs(y) < 1e-6) ? 0 : atan2(y, x)-rads-dRads/2.0;
      double dx = mag * std::cos(rads2);
      double dy = mag * std::sin(rads2);
      return std::pair<double, double>(dx, dy);
    };

    auto coords = localToGlobal(dLocal.first, dLocal.second, rads, dPose(2));
    auto coords1 = localToGlobal(dLocal1.first, dLocal1.second, rads, dPose(2));
    auto coords2 = localToGlobal(dLocal2.first, dLocal2.second, rads, dPose(2));
    dPose << coords.first, coords.second, dPose(2);
    dPos1 << coords1.first, coords1.second;
    dPos2 << coords2.first, coords2.second;

    pCDeg1 = cDeg1;
    pCDeg2 = cDeg2;
    pRads = rads;
  }

  void resetPos() {
    R1.reset_position();
    R2.reset_position();
    pCDeg1 = 0;
    pCDeg2 = 0;
    pRads = getRad();
    dPose << 0, 0, 0;
    dPos1.setZero();
    dPos2.setZero();
  }
}