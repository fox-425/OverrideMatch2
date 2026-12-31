#include "main.h"
#include "motion/control.h"
#include "tracking/tracker.h"
#include "auton.h"
#include "util/heading.h"

#include "display.h"
#include "EMSG.h"

Heading imu(2);
pros::Rotation R1(-19);
pros::Rotation R2(-9);
// pros::Distance D1(3);
// pros::Distance D2(4);
// pros::Distance D3(5);
// pros::Distance D4(12);
Dist DC(21);
Dist D1(3);
Dist D2(4);
Dist D3(5);
Dist D4(12);

Cascade cas(DC, 2400, 100, 0);
Bar bar(35, 0, 50);
Piston claw('A');
Color color;
Drive chassis(cas, bar, claw, color);
Control control(chassis);

void initBar() {chassis.bar.init();}
void initCas() {chassis.cas.init();}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	color.opt.set_led_pwm(100);

	R1.reset_position();
	R2.reset_position();
	if (imu.is_installed()) {
		imu.reset(false);
		while (imu.is_calibrating()) {pros::delay(10);}
	}

	pros::Task driveTask(initBar);
	pros::Task casdeTask(initCas);
	pros::Task trackTask(Tracker::initialize);
	pros::Task displTask(Display::initscreen);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
	Auton::sec15L();
	// Auton::sec15R();
	// Auton::test();
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
	// pros::delay(1000);
	// // runESSBenchmark();
	// pros::screen::print(pros::E_TEXT_SMALL, 0, "OPCONTROL STARTED");
	// while (true){pros::delay(10);}
	uint8_t prev = 0;
	chassis.claw.setVal(false);
	chassis.bar.setTarA(chassis.bar.A_LOW);
	chassis.cas.timeOut = 0;
	while(true) {
		prev = control.digital(prev);
		control.analog(false);
		pros::delay(10);
	}
}


// namespace {
// constexpr std::size_t PARTICLE_COUNT = 500;
// constexpr int ITERATIONS = 1;

// // Prevent the compiler from optimizing away benchmark results.
// volatile float benchmark_result = 0.0f;

// struct Particle {
// 	float x;
// 	float y;
// 	float weight;
// };

// // Structure of arrays.
// struct ParticleSoA {
// 	std::vector<float> x;
// 	std::vector<float> y;
// 	std::vector<float> weight;
// };

// // --------------------------------------------------
// // 1. Normal AoS implementation
// // --------------------------------------------------

// float essAoS(const std::vector<Particle>& particles) {
//     float sum = 0.0f;

//     for (const Particle& particle : particles) {
//         sum += particle.weight * particle.weight;
//     }

//     return 1.0f / sum;
// }

// // --------------------------------------------------
// // 2. AoS -> array -> NEON
// // --------------------------------------------------

// float essAoSArrayNEON(const std::vector<Particle>& particles) {
//     alignas(16) float weights[PARTICLE_COUNT];

//     // Convert AoS weights into a contiguous array.
//     for (std::size_t i = 0; i < PARTICLE_COUNT; ++i) {
//         weights[i] = particles[i].weight;
//     }

//     float32x4_t sum_vec = vdupq_n_f32(0.0f);

//     std::size_t i = 0;

//     for (; i + 4 <= PARTICLE_COUNT; i += 4) {
//         const float32x4_t w = vld1q_f32(&weights[i]);

//         sum_vec = vmlaq_f32(sum_vec, w, w);
//     }

//     // Horizontal reduction.
//     float32x2_t sum_pair = vadd_f32(
//         vget_low_f32(sum_vec),
//         vget_high_f32(sum_vec)
//     );

//     sum_pair = vpadd_f32(sum_pair, sum_pair);

//     float sum = vget_lane_f32(sum_pair, 0);

//     // Handle remaining elements.
//     for (; i < PARTICLE_COUNT; ++i) {
//         sum += weights[i] * weights[i];
//     }

//     return 1.0f / sum;
// }

// // --------------------------------------------------
// // 3. SoA scalar implementation
// // --------------------------------------------------

// float essSoAScalar(const ParticleSoA& particles) {
//     float sum = 0.0f;

//     for (std::size_t i = 0; i < PARTICLE_COUNT; ++i) {
//         const float w = particles.weight[i];
//         sum += w * w;
//     }

//     return 1.0f / sum;
// }

// // --------------------------------------------------
// // 4. SoA NEON implementation
// // --------------------------------------------------

// float essSoANEON(const ParticleSoA& particles) {
//     float32x4_t sum_vec = vdupq_n_f32(0.0f);

//     const float* weights = particles.weight.data();

//     std::size_t i = 0;

//     for (; i + 4 <= PARTICLE_COUNT; i += 4) {
//         const float32x4_t w = vld1q_f32(&weights[i]);

//         sum_vec = vmlaq_f32(sum_vec, w, w);
//     }

//     // Horizontal reduction.
//     float32x2_t sum_pair = vadd_f32(
//         vget_low_f32(sum_vec),
//         vget_high_f32(sum_vec)
//     );

//     sum_pair = vpadd_f32(sum_pair, sum_pair);

//     float sum = vget_lane_f32(sum_pair, 0);

//     for (; i < PARTICLE_COUNT; ++i) {
//         const float w = weights[i];
//         sum += w * w;
//     }

//     return 1.0f / sum;
// }

// // --------------------------------------------------
// // Benchmark runner
// // --------------------------------------------------

// template <typename Function>
// void benchmark(const char* name, Function function, int line) {
//     // Warm up.
//     for (int i = 0; i < 100; ++i) {
//         benchmark_result = function();
//     }

//     const std::uint64_t start = pros::micros();

//     for (int i = 0; i < ITERATIONS; ++i) {
// 			benchmark_result = function();
//     }

//     const std::uint64_t elapsed = pros::micros() - start;

//     const float average_us =
//         static_cast<float>(elapsed) / ITERATIONS;

//     pros::screen::print(
// 			pros::E_TEXT_SMALL,
// 			static_cast<std::int16_t>(line),
// 			"%s: %.4f us/call (%.2f ms total)",
// 			name,
// 			average_us,
// 			static_cast<float>(elapsed) / 1000.0f
//     );
// }

// void runESSBenchmark() {
// 	std::vector<Particle> aos(PARTICLE_COUNT);

// 	ParticleSoA soa;
// 	soa.x.resize(PARTICLE_COUNT);
// 	soa.y.resize(PARTICLE_COUNT);
// 	soa.weight.resize(PARTICLE_COUNT);

// 	float total = 0.0f;

// 	for (std::size_t i = 0; i < PARTICLE_COUNT; ++i) {
// 			const float w = 1.0f + static_cast<float>((i * 37) % 100) / 100.0f;

// 			aos[i].x = static_cast<float>(i);
// 			aos[i].y = static_cast<float>(i);
// 			aos[i].weight = w;

// 			total += w;
// 	}

// 	for (std::size_t i = 0; i < PARTICLE_COUNT; ++i) {
// 			const float w = aos[i].weight / total;

// 			aos[i].weight = w;
// 			soa.weight[i] = w;

// 			soa.x[i] = aos[i].x;
// 			soa.y[i] = aos[i].y;
// 	}

// 	// pros::screen::erase();

// 	pros::screen::print(pros::E_TEXT_SMALL, 0, "========== ESS BENCHMARK ==========");
// 	pros::screen::print(pros::E_TEXT_SMALL, 1, "Particles: %zu", PARTICLE_COUNT);
// 	pros::screen::print(pros::E_TEXT_SMALL, 2, "Iterations: %d", ITERATIONS);

// 	benchmark("AoS scalar", [&]() {
// 		return essAoS(aos);
// 	}, 3);

// 	benchmark("AoS -> array -> NEON", [&]() {
// 		return essAoSArrayNEON(aos);
// 	}, 4);

// 	benchmark("SoA scalar", [&]() {
// 		return essSoAScalar(soa);
// 	}, 5);

// 	benchmark("SoA NEON", [&]() {
// 		return essSoANEON(soa);
// 	}, 6);

// 	// pros::screen::print(pros::E_TEXT_SMALL, 7, "===================================");
// }

// } // namespace