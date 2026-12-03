#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "liblvgl/draw/lv_draw.h"
#include "liblvgl/misc/lv_event.h"
#include "pros/abstract_motor.hpp"
#include "pros/adi.h"
#include "pros/adi.hpp"
#include "pros/colors.hpp"
#include "pros/distance.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <chrono>
#include <ctime>
#include <ranges>
#include <system_error>

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);
// motor groups
pros::MotorGroup leftMotors({-1, -2,-3}, pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({8, 9, 10}, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)
pros::MotorGroup lift({-6,7},pros::MotorGearset::blue);
pros::Motor tog(-4, pros::MotorGearset::green);
pros::Motor intake(5, pros::MotorGearset::green);
pros::Distance ll(11);
pros::Distance lf(19);
pros::Distance lr(20);
pros::Optical togglesensor(21);
pros::Rotation tg(-16);
pros::Rotation sl(15);
// Inertial Sensor on port 10
pros::Imu imu(12);
// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversedx
pros::Rotation horizontalEnc(17);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(18);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, 1.25);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -0.875);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              10.5, // 10 inch track width
                              lemlib::Omniwheel::NEW_275, // using new 4" omnis
                              450, // drivetrain rpm is 360
                              2 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(25, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            170, // derivative gain (kD)
                                            3, // anti windup
                                            0.5, // small error range, in inches
                                            50, // small error range timeout, in milliseconds
                                            1.5, // large error range, in inches
                                            100, // large error range timeout, in milliseconds
                                            10  // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(5, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             46.5, // derivative gain (kD)
                                             3, // anti windup
                                            0.5, // small error range, in inches
                                            50, // small error range timeout, in milliseconds
                                            1.5, // large error range, in inches
                                            100, // large error range timeout, in milliseconds
                                            10  // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.035 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  0, // minimum output where drivetrain will move out of 127
                                  1.01 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);


double kP = 2.5, kD = 7, kG = 0;   // kG ใส่ทีหลัง (ดูด้านล่าง)
double liftTarget = 0;

double liftPos() { return sl.get_position() / 100.0; }   // 0 = ล่างสุด, ยกสูงค่ายิ่งเพิ่ม

void liftLoop() {
    double prev = liftTarget - liftPos();
    while (true) {
        double e = liftTarget - liftPos();
        double p = kP * e + kD * (e - prev) + kG;
        prev = e;
        lift.move(std::clamp(p, -60.0, 127.0));
        pros::delay(10);
    }
}

void liftTo(double target, bool wait = true, int timeout = 1500) {
    static pros::Task* task = nullptr;
    liftTarget = target;
    if (!task) task = new pros::Task(liftLoop);

    if (!wait) return;
    int t = 0, settled = 0;
    while (t < timeout) {
        settled = (fabs(liftTarget - liftPos()) < 2) ? settled + 10 : 0;
        if (settled >= 100) break;
        pros::delay(10);
        t += 10;
    }
}


// Update X และ Y
void updateDistancePose() {

    chassis.setPose(
    (lf.get() - 1840) *
    std::cos((chassis.getPose().theta - 270) *
    std::acos(-1) / 180.0) * 0.0393701,

    (ll.get() - 56) *
    std::cos((chassis.getPose().theta - 270) *
    std::acos(-1) / 180.0) * 0.0393701,

    chassis.getPose().theta
    );
}
bool togActive = false;

double togTarget = 0;
double togKP = 0.8;

int togStartTime = 0;
int togTimeout = 1500;
bool lastB = false;
void moveTog(double target, int timeout) {
    tg.reset_position();

    double error = target;
    double kP = 0.8;

    int startTime = pros::millis();

    while (fabs(error) > 2 &&
           pros::millis() - startTime < timeout) {

        error = target - tg.get_position() / 100.0;

        double power = error * kP;

        if (power > 127) power = 127;
        if (power < -127) power = -127;

        tog.move(power);

        pros::delay(10);
    }

    tog.move(0);
}
void moveTog2(double target, int timeout) {

    // ถ้ากำลังหมุนอยู่ ให้เพิ่มองศาจากเป้าหมายเดิม
    if (togActive) {

        togTarget += target;

    }
    else {

        // เริ่มรอบใหม่
        tg.reset_position();

        togTarget = target;

        togActive = true;
    }

    togTimeout = timeout;
    togStartTime = pros::millis();
}
bool isRed() {

    double hue = togglesensor.get_hue();
    double saturation = togglesensor.get_saturation();

    if ((hue < 20 || hue > 340) &&
        saturation > 50) {

        return true;
    }

    return false;
}

// ===============================
// Spin Until Red
// ===============================

void spinUntilRed() {

    int startTime = pros::millis();

    while (!isRed() &&
           pros::millis() - startTime < 5000) {

        tog.move(127);

        pros::delay(10);
    }

    tog.move(0);
}


/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    imu.is_calibrating();
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
    // chassis.moveToPoint(0, 20, 999999);
    // chassis.turnToHeading(90, 999999);

    intake.move(127);
    liftTo(500, false, 2000);
    moveTog(360, 500);
    intake.move(0);
    chassis.moveToPose(15, 13, 52, 1000, {.lead = 0.1});
    pros::c::delay(800);
    liftTo(50, false , 1000);
    pros::c::delay(300);
    intake.move(-127);
    pros::c::delay(100);
    chassis.moveToPoint(5.2, 7, 1000, {.forwards = false});
    chassis.turnToPoint(12, 2.5, 1000, {.maxSpeed = 80});
    chassis.moveToPoint(12, 2.5, 1000);
    intake.move(127);
    chassis.swingToHeading(165, lemlib::DriveSide::RIGHT, 400);
    pros::c::delay(600);
    liftTo(400, false, 2000);
	pros::c::delay(200);
    chassis.turnToPoint(-3, 15, 500, {.forwards = false, .maxSpeed = 80 });
	chassis.moveToPoint(-3, 15, 1500, {.forwards = false});
    chassis.turnToPoint(-24, 15, 1000, {.maxSpeed = 80});
    liftTo(1200, false, 2000);
    chassis.moveToPoint(-24, 15, 600, {.maxSpeed = 90 , .earlyExitRange = 5});
    pros::c::delay(600);
    chassis.arcade(70, 0);
    liftTo(500, false, 2000);
    pros::c::delay(300);
    intake.move(-127);
    chassis.arcade(0, 0);
    chassis.waitUntilDone();
    chassis.setPose(
    (lf.get() - 1850) *
    std::cos((chassis.getPose().theta - 270) *
    std::acos(-1) / 180.0) * 0.0393701,

    (ll.get() - 15) *
    std::cos((chassis.getPose().theta - 270) *
    std::acos(-1) / 180.0) * 0.0393701,

    chassis.getPose().theta
    );
    chassis.moveToPoint(0, 17.5, 1500, {.forwards = false, .maxSpeed = 70});
    chassis.turnToPoint(16, 37.4, 1000, {.maxSpeed = 60});
    liftTo(50, false, 1000);
    intake.move(-127);
    chassis.moveToPoint(16, 37.4, 2000, {.minSpeed = 50, .earlyExitRange = 0.5});
    chassis.moveToPoint(19.2, 41.47, 1000, {.maxSpeed = 50, .earlyExitRange = 0.5});
    intake.move(127);
    chassis.waitUntilDone();
    liftTo(1200, false, 1000);
    chassis.moveToPoint(40, 47, 600, {.maxSpeed = 90});
    pros::c::delay(600);
    chassis.arcade(80, 0);
    liftTo(400, false, 1000);
    pros::c::delay(400);
    intake.move(-127);
    chassis.arcade(0, 0);
    chassis.moveToPoint(30, 45.5, 1000, {.forwards = false});
    // chassis.turnToHeading(90, 500, {.maxSpeed = 70});
    chassis.waitUntilDone();
    chassis.setPose(
    (1680 - lf.get()) *
    std::cos((chassis.getPose().theta - 90) *
    std::acos(-1) / 180.0) * 0.0393701,

    (lr.get() - 56) *
    std::cos((chassis.getPose().theta - 90) *
    std::acos(-1) / 180.0) * 0.0393701,

    chassis.getPose().theta
	);
    chassis.turnToPoint(40.6, 24.1, 1000, {.earlyExitRange = 2});
    liftTo(50, false, 1000);
    chassis.moveToPoint(40.6, 24.1, 1000, {.minSpeed = 80, .earlyExitRange = 0.5});
    chassis.moveToPoint(43.1, 21.1, 1000, {.maxSpeed = 80, .earlyExitRange = 0.5});
    pros::c::delay(70);
    intake.move(127);
    chassis.turnToPoint(27.5, 15.5, 1000, {.maxSpeed = 70});
    liftTo(1000, false, 1000);
    chassis.moveToPoint(27.5, 15.5, 1000);
    pros::c::delay(600);
    liftTo(300);

}

int liftState = 0;



// =========================
// TOGGLE PID
// =========================

int clickCount = 0;
int clickTime = 0;
bool lastLeft = false;
bool redMode = false;
// Lift PID target
/**
 * Runs in driver control
 */
void opcontrol() {
    bool togState = false;
    bool currentB = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
    intake.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    // controller
    // loop to continuously update motors
    while (true) {
        bool currentB = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        // get joystick positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // move the chassis with curvature drive
        chassis.arcade(leftY, rightX);
        // delay to save resources
        
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            tog.move(-70);
        }
        else {
            tog.move(0);
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            lift.move(127);
            lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            lift.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
            lift.move(-127);
        }
        else {
            lift.move(0);
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            intake.move(127);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            intake.move(-127);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
            intake.move(0);
        }
        if (currentB && !lastB) {

            moveTog2(180, 1500);

        }
        if (togActive) {

            double error =
                togTarget - tg.get_position() / 100.0;

            // Target reached or timeout
            if (fabs(error) <= 2 ||
                pros::millis() - togStartTime >= togTimeout) {

                tog.move(0);

                togActive = false;
            }
            else {

                double power = error * togKP;

                if (power > 127) power = 127;
                if (power < -127) power = -127;

                tog.move(power);
            }
        }
        lastB = currentB;
    pros::c::delay(20);
    }
}