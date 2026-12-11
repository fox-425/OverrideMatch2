#include "auton.h"
#include "move.h"
#include "drive.h"
#include "tracker.h"
#include "EMSG.h"

extern pros::Optical color;
extern pros::Imu imu;

namespace Auton {
  uint8_t getColor() {
    pros::c::optical_rgb_s_t rgb = color.get_rgb();
    double sum = rgb.red + rgb.green + rgb.blue;
    double r = rgb.red / sum;
    double g = rgb.green / sum;
    double b = rgb.blue / sum;
    if (b > 0.4) {
      // blue
      return 3;
    } else if (r > 0.4) {
      if (g > 0.3) {
        // yellow
        return 2;
      } else {
        // red
        return 1;
      }
    } else {
      // none
      return 0;
    }
  }
  
  void sec15L() {
    Tracker::distReset(false, true, false, true);
    Drive::mv(-3000,-3000,-3000,-3000);
    Drive::MC3.move_voltage(-10000);
    uint8_t lastC = getColor();
    while (getColor() != 1) {
      pros::delay(10);
    }
    Drive::mv(0,0,0,0);
    Drive::MC3.move_voltage(0);
    Drive::setBar(-405);
    Drive::setCas(2);

    // move to goal
    Move::moveToPose(18.5, -52.0, 90, {3000, 96});


    // score
    Drive::mv(3000,3000,3000,3000);
    // pros::delay(3000);
    pros::delay(150);
    Drive::claw.set_value(true);
    pros::delay(250);
    Drive::setBar(415);
    Drive::setCas(-2);
    
    // move to next pin
    Drive::mv(12000, -7200, 7200, -2400);
    // pros::delay(2000);
    while (180-imu.get_heading() > 5) {
      pros::delay(10);
    }


    Drive::mv(0,0,0,0);

    // Move 12 inches forward (+Y), keeping the starting heading.
    // if (Move::moveToPoint(0, 10.0, {5000, 96}) != Move::Result::reached) {
    //   EMSG::setText("FAILED");
    // } else {
    //   EMSG::setText("GOOD");
    // }

    // Move 12 inches right (+X) while facing 90 degrees clockwise from start.
    // if (Move::moveToPose(12.0,12.0,90, {5000, 96}) != Move::Result::reached) {
    //   EMSG::setText("FAILED");
    // } else {
    //   EMSG::setText("GOOD");
    // }

    // // Turn in place to a compass heading 180 degrees clockwise from start.
    // if (Move::turnToHeading(90, {5000, 96}) != Move::Result::reached) {
    //   EMSG::setText("FAILED");
    // } else {
    //   EMSG::setText("GOOD");
    // }
  }
}