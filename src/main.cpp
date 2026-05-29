#include "main.h"
ASSET (path_txt);

MotorGroup leftMotors({1, 9});
MotorGroup rightMotors({-2, -10});
MotorGroup intakeMotors({8, -3}); 
Motor intakeLiftMotor(-5); 
Motor trayLiftMotor(7);   


Drivetrain drivetrain(&leftMotors, 
                      &rightMotors, 
                      10.0, 
                      Omniwheel::NEW_4, 
                      200, 
                      2); 


Imu imu(17); 
OdomSensors sensors(nullptr, 
                    nullptr, 
                    nullptr,
                    nullptr, 
                    &imu); 


// PID (D values) to try to prevent oscillation 
ControllerSettings lateral_controller(10, 0, 3, 3, 1, 100, 3, 500, 15);
ControllerSettings angular_controller(3, 0, 10, 3, 1, 100, 3, 500, 10);
//changed the PID values to avoid overshooting... didn't really help with the success of my challenge

Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);


void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    if (pressed) {
        lcd::set_text(2, "I was pressed!");
    } else {
        lcd::clear_line(2);
    }
}


void initialize() {
    lcd::initialize();
    lcd::set_text(1, "Hello Mr Mendendorp if you're marking this");
    lcd::register_btn1_cb(on_center_button);

    intakeLiftMotor.tare_position();
    trayLiftMotor.tare_position();

    intakeLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    trayLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    chassis.calibrate(); 
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void follow_path(){
   // changed these values to match the start of my JerryIO path
   chassis.setPose(35.89, 46.983, 88.381); 

   // Changed lookahead ditance to 5 as my path is very curved and having too large of a look ahead distance means that it will take the most effient route to a distance further away rather in a straight line
   // then i changed it to 12 because it was occiallting a lot. 
   chassis.follow(path_txt, 12, 4000);

   chassis.waitUntilDone();

}

void opcontrol() {
   
    Controller master(CONTROLLER_MASTER);

    const int INTAKE_SPEED = 127;    
    const int ARM_UP_SPEED = 100;    
    const int ARM_DOWN_SPEED = 70;    
    const int TRAY_OUT_SPEED = 50;   
    const int TRAY_IN_SPEED = 70;    

    
    const double LIFT_MAX_POS = 3000.0; 
    const double TRAY_MAX_POS = 1750.0; 


    while (true) {       
         
        int throttle = master.get_analog(ANALOG_LEFT_Y);
        int turn = master.get_analog(ANALOG_RIGHT_X);
        //changed this from curvature to arcade due to preference
        chassis.arcade(throttle, turn);

        if (master.get_digital_new_press(DIGITAL_X)) {
            follow_path();
            //deleted codes here as it repeated previous codes in follow_path because my robot was not following my path (thought it might because one was trying to override the other)
        }

        if (master.get_digital(DIGITAL_R2)) {
            intakeMotors.move(INTAKE_SPEED); 
        } else if (master.get_digital(DIGITAL_L2)) {
            intakeMotors.move(-INTAKE_SPEED);
        } else {
            intakeMotors.brake(); 
        }


        double currentLiftPos = intakeLiftMotor.get_position();
        double currentTrayPos = trayLiftMotor.get_position();

        if (master.get_digital(DIGITAL_R1) && currentLiftPos < LIFT_MAX_POS) {
            intakeLiftMotor.move(ARM_UP_SPEED); 
        } 
        else if (master.get_digital(DIGITAL_L1) && currentLiftPos > 0) {
            intakeLiftMotor.move(-ARM_DOWN_SPEED);
        } else {
            intakeLiftMotor.brake(); 
        }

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
