#pragma once

#include "main.h"

namespace Drive {
  // devices
  inline pros::Controller primary(pros::E_CONTROLLER_MASTER);
  inline pros::Motor M1(-18);
  inline pros::Motor M2(8);
  inline pros::Motor M3(10);
  inline pros::Motor M4(-20);
  inline pros::Motor MC1(-16);
  inline pros::Motor MC2(6);
  inline pros::Motor MC3(-7);
  inline pros::Motor MB1(-1);
  inline pros::Motor MB2(11);
  inline pros::adi::DigitalOut claw('A');
  // extern pros::Imu imu;

  // color consts
  static constexpr uint8_t COLOR_N = 0;
  static constexpr uint8_t COLOR_R = 1;
  static constexpr uint8_t COLOR_Y = 2;
  static constexpr uint8_t COLOR_B = 3;

  // bar values
  inline double tarAngle = -420;
  inline bool clawV = false;
  inline bool clawB = false;
  inline uint32_t clawT = 0;
  inline int state = 0;

  // cas values
  inline bool lastCon = false;
  inline double lastEx = 0;
  inline double casMV = 0;
  inline double tarEx = 0;
  inline uint32_t casT = 0;
  inline bool hold = false;

  // control values
  inline std::array<double, 4> prevMVs = {0,0,0,0};

  void brake();
  void brake(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::MotorBrake mode);

  void mv(float mv1, float mv2, float mv3, float mv4);
  uint8_t getColor();
  
  void initBar();
  double getBar();
  void setBar(double angle);
  void mvBar(double mv);

  void initCas();
  double getCas();
  void setCas(double ext);
  void mvCas(double mv);

  void analog(bool fieldCentric = true);
  uint8_t digital(uint8_t prev);
}