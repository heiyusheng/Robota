#include "main.h"
ASSET (path_txt);//means path_txt
// --- Motors ---
// Standard PROS motor groups. (Negative ports reverse the motor)
MotorGroup leftMotors({1, 9});
MotorGroup rightMotors({-2, -10});
MotorGroup intakeMotors({8, -3}); 
Motor intakeLiftMotor(-5); 
Motor trayLiftMotor(7);   

// --- Drivetrain Configuration ---
Drivetrain drivetrain(&leftMotors, // left motor group
                      &rightMotors, // right motor group
                      10.0, // track width changed to 10
                      Omniwheel::NEW_4, // using new 4" omnis
                      200, // drivetra`in rpm
                      2); // horizontal drift (2 is standard for normal drive)

// --- Odometry Sensors ---
Imu imu(17); 
OdomSensors sensors(nullptr, // vertical tracking wheel 1
                    nullptr, // vertical tracking wheel 2
                    nullptr, // horizontal tracking wheel 1
                    nullptr, // horizontal tracking wheel 2
                    &imu); // inertial sensor

// --- PID Controllers ---
// Placeholder values - you will need to tune these!
// Tuned controler setting to a
ControllerSettings lateral_controller(10, 0, 3, 3, 1, 100, 3, 500, 15);
ControllerSettings angular_controller(3, 0, 10, 3, 1, 100, 3, 500, 10);
//changed the PId values to avid overshooting

// --- Initialize Chassis ---
Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);


/**
 * A callback function for LLEMU's center button.
 */
void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    if (pressed) {
        lcd::set_text(2, "I was pressed!");
    } else {
        lcd::clear_line(2);
    }
}

/**
 * Runs initialization code.
 */
void initialize() {
    lcd::initialize();
    lcd::set_text(1, "Hello BH Student!");
    lcd::register_btn1_cb(on_center_button);

     // --- Encoder Calibration ---
    intakeLiftMotor.tare_position();
    trayLiftMotor.tare_position();
    
    // Set brake modes so they hold position
    intakeLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    trayLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // Calibrate the chassis (calibrates the IMU and starts odometry)
    chassis.calibrate(); 
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void follow_path(){
   // 1. Set Start position
   // changes these values to match the start of my JerryIO path
   chassis.setPose(35.89, 46.983, 88.381); 

   // 2.Follow the Path
   // Changed lookahead sitance to 5, as my path is very curved and having too large of a look ahead distance means that it will take the most effient route to a distance further away rather in a straight line
   chassis.follow(path_txt, 12, 4000);

   // 3. Wait for Completion
   // This prevents the robot from skipping to the next line of code before it finishes driving.
   chassis.waitUntilDone();

}

/**
 * Runs the operator control code.
 */
void opcontrol() {
    // Thanks to PROS_USE_SIMPLE_NAMES, we can just say CONTROLLER_MASTER
    Controller master(CONTROLLER_MASTER);

   // --- Speed Limits ---
    const int INTAKE_SPEED = 127;    
    const int ARM_UP_SPEED = 100;    
    const int ARM_DOWN_SPEED = 70;    
    const int TRAY_OUT_SPEED = 50;   
    const int TRAY_IN_SPEED = 70;    

    // --- Encoder Limits (Software Hard Stops) ---
    const double LIFT_MAX_POS = 3000.0; 
    const double TRAY_MAX_POS = 1750.0; 


    while (true) {       
         // --- Manual Drive Logic ---
        int throttle = master.get_analog(ANALOG_LEFT_Y);
        int turn = master.get_analog(ANALOG_RIGHT_X);
        //changed this from curvature to arcade because i wanted to
        chassis.arcade(throttle, turn);

        // --- Metric Movement Test (~30cm) ---
        if (master.get_digital_new_press(DIGITAL_X)) {
            follow_path();
            //deleted codes here as it repeated previous codes in follow_path
        }


        // --- Intake Control ---
        if (master.get_digital(DIGITAL_R2)) {
            intakeMotors.move(INTAKE_SPEED); 
        } else if (master.get_digital(DIGITAL_L2)) {
            intakeMotors.move(-INTAKE_SPEED);
        } else {
            intakeMotors.brake(); 
        }


       // --- Get Current Positions ---
        double currentLiftPos = intakeLiftMotor.get_position();
        double currentTrayPos = trayLiftMotor.get_position();

        // --- 4. Main Lift Arm Control with Limits ---
        if (master.get_digital(DIGITAL_R1) && currentLiftPos < LIFT_MAX_POS) {
            intakeLiftMotor.move(ARM_UP_SPEED); 
        } 
        else if (master.get_digital(DIGITAL_L1) && currentLiftPos > 0) {
            intakeLiftMotor.move(-ARM_DOWN_SPEED);
        } else {
            intakeLiftMotor.brake(); 
        }

        // --- 5. Tray Linear Lift Control with Limits ---
        if (master.get_digital(DIGITAL_UP) && currentTrayPos < TRAY_MAX_POS) {
            trayLiftMotor.move(TRAY_OUT_SPEED); 
        } 
        else if (master.get_digital(DIGITAL_DOWN) && currentTrayPos > 0) {
            trayLiftMotor.move(-TRAY_IN_SPEED);
        } else {
            trayLiftMotor.brake(); 
        }


        delay(10); 
    }
}
