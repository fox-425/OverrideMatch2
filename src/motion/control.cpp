#include "control.h"

Control::Control(Drive& chassis):
  chassis(chassis), primary(pros::Controller(pros::E_CONTROLLER_MASTER)), prevMVs({0,0,0,0})
{}

void Control::scoreLow() {
  chassis.claw.setVal(true); // open
  chassis.bar.delay = 250; // add 250ms delay to bar
  chassis.bar.setTarA(chassis.bar.A_HIGH); // set to high angle
}

void Control::scoreHigh() {
  chassis.claw.setVal(true); // open
  chassis.cas.delay = 250; // add 250ms delay to cascade
  chassis.cas.moveTar(5); // move cascade 5 in up from prev pos
}

void Control::analog(bool fieldCentric) {
  std::array<float,3> dir = {
    (float)primary.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
    (float)primary.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X),
    (float)primary.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)
  };
  float temp[] = {dir[0] + dir[1] + dir[2],
                  dir[0] - dir[1] - dir[2],
                  dir[0] + dir[1] - dir[2],
                  dir[0] - dir[1] + dir[2]};

  // not yet
  if (fieldCentric) {}

  float32x4_t mvs = vld1q_f32(temp);
  float32x4_t absMvs = vabsq_f32(mvs);
  
  float32x2_t max_pairs = vmax_f32(vget_low_f32(absMvs), vget_high_f32(absMvs));
  float maxVal = std::max(vget_lane_f32(max_pairs, 0), vget_lane_f32(max_pairs, 1));
  if (maxVal > 127.0) {mvs = vmulq_n_f32(mvs, 127.0 / maxVal);}
  mvs = vmulq_n_f32(mvs, 12000.0 / 127.0);
  std::array<double, 4> mvs2 = {vgetq_lane_f32(mvs, 0), vgetq_lane_f32(mvs, 1), vgetq_lane_f32(mvs, 2), vgetq_lane_f32(mvs, 3)};
  std::array<double, 4> diffs = {
    mvs2[0]-prevMVs[0],
    mvs2[1]-prevMVs[1],
    mvs2[2]-prevMVs[2],
    mvs2[3]-prevMVs[3]};

  constexpr double max_accel_step = 500.0;

  for (std::size_t i = 0; i < mvs2.size(); i++) {
    const double previous = prevMVs[i];
    const double target = mvs2[i];

    const bool reversing = (previous < 0.0 && target > 0.0) || (previous > 0.0 && target < 0.0);

    if (reversing) {mvs2[i] = 0.0;
    } else if (std::abs(target) > std::abs(previous)) {
      const double increase = std::abs(target) - std::abs(previous);
      mvs2[i] = previous + std::copysign(std::min(increase, max_accel_step), target);
    }
  }

  chassis.mv(mvs2[0], mvs2[1], mvs2[2], mvs2[3]);
  prevMVs = mvs2;
}

uint8_t Control::digital(uint8_t prev) {
  bool R1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R1); // cascade up
  bool R2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R2); // cascade down
  bool L1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_L1); // scoring button
  bool B3 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN); // claw/up down toggle
  bool L2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_L2); // spin toggle
  bool B = primary.get_digital(pros::E_CONTROLLER_DIGITAL_B); // toggle in/out position
  
  bool pB = prev & 0b00000001;
  bool pL1 = prev & 0b00000010;
  bool pB3 = prev & 0b00000100;

  double ang = -395;
  //-395
  //-90
  //410

  if (R1 && !R2) {
    chassis.cas.timeOut = 10; // timeout in 1000ms for cascade
    chassis.cas.mvTar(12000); // cascade going up
  } else if (R2 && !R1) {
    chassis.cas.timeOut = 10; // timeout in 1000ms for cascade
    chassis.cas.mvTar(-8000); // cascade going down
  } else if (L2) {
    chassis.cas.spin(); // spin toggle
  } else {
    chassis.cas.hold(); // hold cascade in place
  }

  double barTarA = chassis.bar.pid.target;
  // change bar angle
  if (B && !pB) { // toggle in/out position
    if (barTarA == chassis.bar.A_INTAKE) { // checking if is in intake angle
      chassis.claw.setVal(false); // close
      chassis.bar.delay = 250; // add 250 ms delay to bar
      chassis.cas.delay = 250; // add 250 ms delat to cascade
      chassis.cas.timeOut = 1000; // timeout in 1000ms for cascade
      chassis.cas.moveTar(2); // move cascade 2 in up
      chassis.bar.setTarA(chassis.bar.A_LOW); // set angle to low
    } else { // not in intake position
      chassis.claw.setVal(true); // open
      chassis.cas.timeOut = 1000; // timeout in 1000ms for cascade
      chassis.cas.moveTar(-2); // move cascade 2 in down
      chassis.bar.setTarA(chassis.bar.A_INTAKE); // set angle to intake
    }
  }

  // claw/change scoring angle
  if (B3 && !pB3) { // B3 button
    if (barTarA != chassis.bar.A_INTAKE) { // toggle upper and lower scoring angle if in scoring angle
      if (barTarA == chassis.bar.A_LOW) { // if in low angle
        chassis.bar.setTarA(chassis.bar.A_HIGH); // set to high angle
      } else {
        chassis.bar.setTarA(chassis.bar.A_LOW); // set to low angle
      }
    } else { // in intake angle
      chassis.claw.toggle(); // toggle claw
    }
  }

  // scoring
  if (L1 && !pL1) { // score button
    if (barTarA == chassis.bar.A_LOW) { // if in low scoring angle
      scoreLow();
    } else { // is in high scoring angle
      scoreHigh();
    }
  }

  prev = B ? 0b00000001 : 0;
  prev |= L1 ? 0b00000010 : 0;
  prev |= B3 ? 0b00000100 : 0;
  return prev;
}