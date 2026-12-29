#include "auton.h"
#include "move.h"
#include "motion/drive.h"
#include "tracking/tracker.h"
#include "EMSG.h"

extern Drive chassis;
extern pros::Imu imu;
extern pros::Distance D1;
extern pros::Distance D2;
extern pros::Distance D3;
extern pros::Distance D4;

namespace Auton {
  void test() {
    Tracker::setPos(0,0,0);
    chassis.mv(3000, 3000, 3000, 3000);
    pros::delay(500);
    chassis.mv(0, 0, 0, 0);
  }

  void sec15L() {
    /*
	  Tracker::setPos(0, 0, 0);
    Tracker::distReset(false, true, false, true);
    chassis.mv(-3500,-3500,-3500,-3500);
    chassis.cas.spin(-10000);
    uint8_t lastC = chassis.color.getColor();
    while (chassis.color.getColor() != Drive::TARCOLOR) {
      pros::delay(10);
    }
    chassis.mv(0,0,0,0);
    Drive::MC3.move_voltage(0);
    Drive::setBar(-390);
    Drive::setCas(1.75);

    // move to goal
    Move::moveToPose(18.5, -51.5, 90, {1500, 96});

    // score 1st pin
    Drive::mv(3000,3000,3000,3000);
    pros::delay(400);
    Drive::setCas(-1);
    pros::delay(100);
    Drive::claw.set_value(true);
    pros::delay(250);
    // Drive::clawT = 250;
    // Drive::casT = 250;
    Drive::setBar(415);
    Drive::setCas(-1);
    
    // turn around goal to next pin
    Drive::mv(4000, 2000, -4000, 10000);
    // pros::delay(2000);
    uint32_t end = pros::millis() + 1000;
    while (180-imu.get_heading() > 15 && pros::millis() < end) {
      pros::delay(10);
    }
    
    // move to next pin
    Move::moveToPose(24.5, -37.125, 180, {1500, 96});
    
    // get pin and cup
    end = pros::millis() + 1000;
    if (D3.get_distance() < 127) {
      Drive::mv(-2500,-2500,-2500,-2500);
      while (D3.get_distance() > 25 && pros::millis() < end) {
        pros::delay(10);
      }
    } else {
      Move::moveToPose(24.5, -36.5, 180, {3000, 96});
    }
    Drive::claw.set_value(false);
    pros::delay(250);
    // Drive::clawT = 250;
    // Drive::casT = 250;
    Drive::setBar(-395);
    Drive::setCas(5.5);
    
    // move back to goal
    Move::moveToPose(25, -45, 180, {1500, 96});
    
    // score
    Drive::mv(3000,3000,3000,3000);
    // pros::delay(3000);
    pros::delay(500);
    Drive::claw.set_value(true);
    pros::delay(250);
    Drive::setBar(415);
    Drive::setCas(-6);
    
    // turn around goal to next pin
    Drive::mv(3000, 3000, -5000, 11000);
    // pros::delay(2000);
    while (270-imu.get_heading() > 15) {
      pros::delay(10);
    }

    // turn to align to last pin
    Move::turnToHeading(265, {1000, 96});
    
    // move to last pin
    Move::moveToPose(40, -50, 265, {1500, 96});
    
    // get last pin
    end = pros::millis() + 1000;
    if (D3.get_distance() < 127) {
      Drive::mv(-2500,-2500,-2500,-2500);
      while (D3.get_distance() > 25 && pros::millis() < end) {
        pros::delay(10);
      }
    } else {
      Move::moveToPose(41, -50, 265, {1500, 96});
    }
    Drive::claw.set_value(false);
    pros::delay(250);
    // Drive::clawT = 250;
    // Drive::casT = 250;
    Drive::setBar(-395);
    Drive::setCas(9);
    pros::delay(250);
    
    // move back to goal
    Move::moveToPose(31, -51.5, 270, {1500, 96});
    
    // score
    Drive::mv(4000,4000,4000,4000);
    // pros::delay(3000);
    pros::delay(850);
    Drive::claw.set_value(true);
    pros::delay(250);
    Drive::setBar(415);
    Drive::setCas(-7);
    pros::delay(250);

    // */
    chassis.mv(0,0,0,0);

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

  void sec15R() {
    /*
	  Tracker::setPos(0, 0, 0);
    Drive::hold = true;
    Tracker::distReset(false, true, false, true);
    Drive::mv(-3500,-3500,-3500,-3500);
    Drive::MC3.move_voltage(-9500);
    uint8_t lastC = Drive::getColor();
    while (Drive::getColor() != Drive::TARCOLOR) {
      pros::delay(10);
    }
    Drive::mv(0,0,0,0);
    Drive::MC3.move_voltage(0);
    Drive::setBar(-390);
    Drive::setCas(1.75);

    // move to goal
    Move::moveToPose(-14, -52.5, 270, {1500, 96});
    
    // score 1st pin
    Drive::mv(3000,3000,3000,3000);
    pros::delay(400);
    Drive::setCas(-1);
    pros::delay(100);
    Drive::claw.set_value(true);
    pros::delay(250);
    // Drive::clawT = 250;
    // Drive::casT = 250;
    Drive::setBar(415);
    Drive::setCas(-1);
    /*
    // turn around goal to next pin
    Drive::mv(-4000, -2000, 4000, -10000);
    // pros::delay(2000);
    uint32_t end = pros::millis() + 1000;
    while (imu.get_heading()-180 > 15 && pros::millis() < end) {
      pros::delay(10);
    }
    /*
    // move to next pin
    Move::moveToPose(-24.5, -37.125, 180, {1500, 96});
    /*
    // get pin and cup
    end = pros::millis() + 1000;
    if (D4.get_distance() < 127) {
      Drive::mv(-2500,-2500,-2500,-2500);
      while (D4.get_distance() > 25 && pros::millis() < end) {
        pros::delay(10);
      }
    } else {
      Move::moveToPose(-24.5, -36.5, 180, {3000, 96});
    }
    Drive::claw.set_value(false);
    pros::delay(250);
    // Drive::clawT = 250;
    // Drive::casT = 250;
    Drive::setBar(-395);
    Drive::setCas(5.5);

    // move back to goal
    Move::moveToPose(-25, -45, 180, {1500, 96});

    // score
    Drive::mv(3000,3000,3000,3000);
    // pros::delay(3000);
    pros::delay(500);
    Drive::claw.set_value(true);
    pros::delay(250);
    Drive::setBar(415);
    Drive::setCas(-6);

    // turn around goal to next pin
    Drive::mv(-3000, -3000, 5000, -11000);
    // pros::delay(2000);
    while (imu.get_heading()-90 > 15) {
      pros::delay(10);
    }

    // turn to align to last pin
    Move::turnToHeading(95, {1000, 96});

    // move to last pin
    Move::moveToPose(-40, -50, 95, {1500, 96});

    // get last pin
    end = pros::millis() + 1000;
    if (D4.get_distance() < 127) {
      Drive::mv(-2500,-2500,-2500,-2500);
      while (D4.get_distance() > 25 && pros::millis() < end) {
        pros::delay(10);
      }
    } else {
      Move::moveToPose(-41, -50, 95, {1500, 96});
    }
    Drive::claw.set_value(false);
    pros::delay(250);
    // Drive::clawT = 250;
    // Drive::casT = 250;
    Drive::setBar(-395);
    Drive::setCas(9);
    pros::delay(250);

    // move back to goal
    Move::moveToPose(-31, -51.5, 90, {1500, 96});

    // score
    Drive::mv(4000,4000,4000,4000);
    // pros::delay(3000);
    pros::delay(850);
    Drive::claw.set_value(true);
    pros::delay(250);
    Drive::setBar(415);
    Drive::setCas(-7);
    pros::delay(250);

    // */
    chassis.mv(0,0,0,0);
  }
}
