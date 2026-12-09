#include "drive.h"
#include "odom.h"

namespace Drive {
  pros::Motor M1(M1_PORT, pros::MotorGearset::blue);
  pros::Motor M2(M2_PORT, pros::MotorGearset::blue);
  pros::Motor M3(M3_PORT, pros::MotorGearset::blue);
  pros::Motor M4(M4_PORT, pros::MotorGearset::blue);

  void brake() {
    M1.brake();
    M2.brake();
    M3.brake();
    M4.brake();
  }
  void brake(pros::motor_brake_mode_e_t mode) {
    pros::MotorBrake prev = M1.get_brake_mode();
    setBrakeMode(mode);
    brake();
    setBrakeMode(prev);
  }
  void setBrakeMode(pros::motor_brake_mode_e_t mode) {
    M1.set_brake_mode(mode);
    M2.set_brake_mode(mode);
    M3.set_brake_mode(mode);
    M4.set_brake_mode(mode);
  }
  void setBrakeMode(pros::MotorBrake mode) {
    M1.set_brake_mode(mode);
    M2.set_brake_mode(mode);
    M3.set_brake_mode(mode);
    M4.set_brake_mode(mode);
  }

  void mv(Eigen::Vector3f dir) {
    // Eigen::Vector4f mvs;
    // mvs << dir.x() + dir.y() + dir.z(),
    //        dir.x() - dir.y() - dir.z(),
    //        dir.x() - dir.y() + dir.z(),
    //        dir.x() + dir.y() - dir.z();

    float32x4_t mvs = {0,0,0,0};
    
    double maxVal = std::max({
      std::abs(mvs(0)),
      std::abs(mvs(1)),
      std::abs(mvs(2)),
      std::abs(mvs(3))
    });

    mvs(0) = mvs(0) / maxVal * 127.0;
    mvs(1) = mvs(1) / maxVal * 127.0;
    mvs(2) = mvs(2) / maxVal * 127.0;
    mvs(3) = mvs(3) / maxVal * 127.0;

    M1.move_voltage(fl / 127.0 * DRIVE_MAX_VOLTAGE);
    M2.move_voltage(fr / 127.0 * DRIVE_MAX_VOLTAGE);
    M3.move_voltage(bl / 127.0 * DRIVE_MAX_VOLTAGE);
    M4.move_voltage(br / 127.0 * DRIVE_MAX_VOLTAGE);
  }

  void opcontrol(
      int forward,
      int strafe,
      int turn,
      bool fieldCentric
  ) {

      double f = forward;
      double s = strafe;

      if (fieldCentric) {

          double heading =
              Odom::getPose().theta *
              M_PI / 180.0;

          double tempF =
              f * cos(heading) +
              s * sin(heading);

          double tempS =
              -f * sin(heading) +
              s * cos(heading);

          f = tempF;
          s = tempS;
      }

      set(f, s, turn);
  }
}