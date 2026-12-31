#include "main.h" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/misc.h"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include <cmath>

// ----------- ROBOT CONFIGURATION ----------- //
// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// drivetrain motor groups
pros::MotorGroup leftMotors({2, 3, -4}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({-11, 12, -13}, pros::MotorGearset::blue);

// systems
pros::Motor intake(10, pros::MotorGearset::green); // 5.5w

pros::MotorGroup liftMotors({14, -15}, pros::MotorGearset::blue); // 11w,11w

// sensors
pros::Imu imu(16);

// pneumatics
pros::adi::Pneumatics gearShift('G', true);

// tracking wheels
pros::Rotation horizontalEnc(20);
pros::Rotation verticalEnc(-9);
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, 0.75);
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -2.75);

// odom sensors
lemlib::OdomSensors sensors(&vertical, nullptr, &horizontal, nullptr, &imu);

// drive curves
lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.019);
lemlib::ExpoDriveCurve steerCurve(3, 10, 1.019);

// ----------- DRIVETRAINS & PID ----------- //

// drivetrain settings
lemlib::Drivetrain drivetrainS(&leftMotors, &rightMotors, 12.5, lemlib::Omniwheel::NEW_275, 450, 2);
lemlib::Drivetrain drivetrainF(&leftMotors, &rightMotors, 12.5, lemlib::Omniwheel::NEW_275, 450, 2);

// controllers
lemlib::ControllerSettings linearControllerS(11, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              44, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);
lemlib::ControllerSettings linearControllerF(11, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              44, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);
lemlib::ControllerSettings angularControllerS(3, // proportional gain (kP) 3
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD) 10
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);
lemlib::ControllerSettings angularControllerF(3, // proportional gain (kP) 3
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD) 10
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// chassis
lemlib::Chassis chassisS(drivetrainS, linearControllerS, angularControllerS, sensors, &throttleCurve, &steerCurve);
lemlib::Chassis chassisF(drivetrainF, linearControllerF, angularControllerF, sensors, &throttleCurve, &steerCurve);

lemlib::Chassis* chassis = &chassisF;

bool gear = true; // true is fast
void setGear(bool fast) {
    chassis->waitUntilDone(); // since it's a pointer, -> must be used in place of .
    if (fast) gearShift.extend();
    else gearShift.retract();
    chassis = fast ? &chassisF : &chassisS;
    gear = fast;
}

void toggleGear() {
    setGear(!gear);
}

// -------------------- QUICK CONFIGURATION -------------------- //
constexpr int side = 1; // 1 = right, -1 = left

// -------------------- VARIABLE DEFS -------------------- //


// -------------------- FUNCTIONS -------------------- //
void liftMoveMax(pros::Motor& motor, int voltage, int currentThreshold = 2000) {
    motor.move(voltage);
    pros::delay(150); 
    
    while (motor.get_current_draw() < currentThreshold) {
        pros::delay(10);
    }
    
    motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    motor.brake();
}

// -------------------- PROS Callbacks -------------------- //
/* Init code upon program being run */
bool logDebug = false;
void initialize() {
    pros::lcd::initialize();
    chassis->calibrate();

    // hold cascade lift
    liftMotors.set_brake_mode_all(pros::MotorBrake::hold);
    liftMotors.tare_position_all();

    // IMPORTANT: make tasks static so they don't get destroyed when initialize() returns
    static pros::Task screenTask([] {
        while (true) {
            lemlib::Pose chass = chassis->getPose();
            pros::lcd::print(0, "X: %f", chass.x);
            pros::lcd::print(1, "Y: %f", chass.y); 
            pros::lcd::print(2, "Theta: %f", chass.theta); 

            if (logDebug) {
                std::printf(
                    "Chassis:\nX: %f\nY: %f\nTheta: %f\n",
                    chass.x,
                    chass.y,
                    chass.theta
                );
            }

            lemlib::telemetrySink()->info("Chassis pose: {}", chass);

            pros::delay(50);
        }
    });
}

/* Match end robot state */
void disabled() {

}

/* Init code that only runs in competition mode */
void competition_initialize() {}

/* Code that runs during autonomous period */
void autonomous() {

}

// -------------------- Driver Control -------------------- //
bool driveDirection = true; // default direction, brain side
int modifier = driveDirection ? 1 : -1;

/* Code that runs during driver control; The manual controls for the robot */
void opcontrol() {
    while (true) {
        int leftY = modifier*controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis->arcade(leftY, rightX);

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            driveDirection = !driveDirection;
            modifier = driveDirection ? 1 : -1;
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
            toggleGear();
        }

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            intake.move(-127);
        } else {
            intake.move(0);
        }

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            liftMotors.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            liftMotors.move(-127); // TODO: limiters for when top is detected, with an override button
        } else {
            liftMotors.brake(); 
        }

        // should be used only in defense and KOTH
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            chassis->setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        } else if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            chassis->setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        } 

        pros::delay(25);
    }
}
