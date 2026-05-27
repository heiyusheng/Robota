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
                      12.0, // track width (12 inches)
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
ControllerSettings lateral_controller(8, 0, 25, 3, 1, 100, 3, 500, 15);
ControllerSettings angular_controller(4, 0, 35, 3, 1, 100, 3, 500, 0);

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
   // The X, Y, and Heading must exactly match the start of your JerryIO path!
   chassis.setPose(64.146, 64.723, 86.553); 

   // 2.Follow the Path
   // Paramenters; (Asset Name, Lookhead Distance, Timeout in milliseconds)
   chassis.follow(path_txt, 5, 4000);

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
        
        chassis.arcade(throttle, turn);

        // --- Metric Movement Test (~30cm) ---
        if (master.get_digital_new_press(DIGITAL_X)) {
            chassis.setPose(64.146, 64.723, 86.553);
            chassis.follow(path_txt, 10, 8000);
            chassis.waitUntilDone();
            continue;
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
