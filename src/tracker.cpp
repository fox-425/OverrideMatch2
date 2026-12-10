#include "tracker.h"

namespace Tracker {
  void initialize() {
    x = 0;
    y = 0;
    rot = 0;
    while (true) {
      // predict -> get est dx and dy from odom
      Odom::update();

      // get covariance
      EKF::update(Odom::dPose(0), Odom::dPose(1), Odom::dPose(2));
      EKF::updateRead(imu.get_rotation() * M_PI / 180.0);

      // set pose values
      x += EKF::dPose(0);
      y += EKF::dPose(1);
      rot += EKF::dPose(2);

      pros::delay(10);
    }
  }

  void setPos(double x, double y, double rot) {
    Tracker::x = x;
    Tracker::y = y;
    Tracker::rot = rot;
  }
}