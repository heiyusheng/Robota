
#include "main.h"
#include <cmath>

MotorGroup leftMotors({1, 9});
MotorGroup rightMotors({-2, -10});

// sorting arm motor
Motor frontMotor(3);

// Distance sensor
pros::Distance distanceSensor(5);

// Your optical sensor
pros::Optical optical_sensor(6);

Drivetrain drivetrain(
    &leftMotors,
    &rightMotors,
    10.0,
    Omniwheel::NEW_4,
    200,
    2
);

Imu imu(17);

OdomSensors sensors(
    nullptr, nullptr, nullptr, nullptr, &imu
);

ControllerSettings lateral_controller(
    10, 0, 3, 3, 1, 100, 3, 500, 15
);

ControllerSettings angular_controller(
    3, 0, 10, 3, 1, 100, 3, 500, 10
);

Chassis chassis(
    drivetrain,
    lateral_controller,
    angular_controller,
    sensors
);

//move arm left
// positive voltage moves this arm toward the left stop
const int LEFT_DIRECTION = 1;

// Calibrate the robot so the left stop becomes zero after the robot finds it (after it feels the first reisstance form the supports that limit its range)
const int ARM_LEFT = 0;

// Arm motor speed in revolutions per minute.
const int ARM_SPEED = 25;

// Distance to move forward before hitting the block. 
//Trial 3: In the begining, I set this as 13 cm, but because the tip of my arm only reached the middle of the block, it would just rotates the block instead of pushing it aside, so I changed it to 18 cm so that my arm can reach the entirety of the block and sucessfully pishes it aside to clear the path
const double FORWARD_CM = 18;

// Brakes drivetrain
void stopDriving() {
    leftMotors.brake();
    rightMotors.brake();
}

// Use resistance only at startup to find the left stop.
// Trial 5: The arm stopped as soon as it touched the block. I moved resistance detection to startup
bool homeArmLeft(double& rightTarget) {
    const int homeVoltage = 1500; // millivolts
    const int sampleTime = 20;
    const int startupTime = 200;
    const int stoppedTimeNeeded = 200;
    const int timeout = 2000;

    pros::lcd::set_text(4, "Finding left stop");

    // Start with the arm at the right-side position.
    double startPosition = frontMotor.get_position();
    if (!std::isfinite(startPosition) || startPosition == PROS_ERR_F) {
        pros::lcd::set_text(4, "Arm encoder error");
        return false;
    }

    if (frontMotor.move_voltage(LEFT_DIRECTION * homeVoltage) == PROS_ERR) {
        frontMotor.brake();
        pros::lcd::set_text(4, "Arm motor error");
        return false;
    }

    // Give the arm time to start moving.
    pros::delay(startupTime);
    int stoppedTime = 0;

    for (int time = startupTime; time < timeout; time += sampleTime) {
        pros::delay(sampleTime);
        double speed = frontMotor.get_actual_velocity();

        if (!std::isfinite(speed) || speed == PROS_ERR_F) {
            frontMotor.brake();
            pros::lcd::set_text(4, "Arm speed error");
            return false;
        }

        // When the powered motor stays almost still, treat it as the left stop.
        // Trial 5: I check for the motor staying below 2 rpm for 200 ms to find the stop when the arm touches the supporting beams.
        if (std::abs(speed) < 2.0) {
            stoppedTime += sampleTime;
        } else {
            stoppedTime = 0;
        }

        if (stoppedTime >= stoppedTimeNeeded) {
            frontMotor.brake();

            double leftStop = frontMotor.get_position();
            if (!std::isfinite(leftStop) || leftStop == PROS_ERR_F) {
                pros::lcd::set_text(4, "Arm encoder error");
                return false;
            }

            // Use the same 3-degree tolerance as moveArm.
            if (LEFT_DIRECTION * (leftStop - startPosition) <= 3.0) {
                pros::lcd::set_text(4, "Start arm on right");
                return false;
            }

            // Set starting arm position as zero.
            if (frontMotor.tare_position() == PROS_ERR) {
                pros::lcd::set_text(4, "Arm zeroing failed");
                return false;
            }
            // Trial 6: At first, i would have my arm raoate 180 degrees, however, because my arm's roation was limited by the supports, my robot would just stop runnign because i could never reach 180 degrees, so i tested 130 degrees and it was enough for the robot to push the block far enough to clear its path and not hit the supporting rod.
            rightTarget = -LEFT_DIRECTION * 130.0;
            pros::lcd::print(4, "Arm travel: %.1f deg", std::abs(rightTarget));
            return true;
        }
    }

    // Stop the arm if it takes too long.
    frontMotor.brake();
    pros::lcd::set_text(4, "Left stop timed out");
    return false;
}

// Moves the arm to a chosen motor position using only the encoder.
// Trial 4: The short swing left the block in my path, so I tried pushing until the arm felt resistance.
// Trial 5: Touching the block also caused resistance, so I switched to encoder targets for the actual push.
bool moveArm(double target) {
    double start = frontMotor.get_position();

    if (!std::isfinite(start) || start == PROS_ERR_F) {
        frontMotor.brake();
        return false;
    }

    if (frontMotor.move_absolute(target, ARM_SPEED) == PROS_ERR) {
        frontMotor.brake();
        return false;
    }

    // Allow more time for a longer swing.
    // At 1 rpm,  motor turns 6 degrees per second.
    double travel = std::abs(target - start);
    int expectedTime = static_cast<int>(1000.0 * travel / (6.0 * ARM_SPEED));
    int timeout = 1000 + 2 * expectedTime;

    for (int time = 0; time < timeout; time += 20) {
        double position = frontMotor.get_position();

        if (!std::isfinite(position) || position == PROS_ERR_F) {
            frontMotor.brake();
            return false;
        }

        // Show actual and target motor degrees on the brain.
        pros::lcd::print(5, "Arm: %.0f / %.0f deg", position, target);

        // I widened the right-side tolerance from 3 to 10 degrees so sorting can continue if the swing falls a little short because my robot stopped running mid program many times because it was more than 3 degrees off. The left side still uses 3 degrees.        
        if ((target == ARM_LEFT && std::abs(position - target) < 3) ||
            (target != ARM_LEFT && std::abs(position - target) <= 10)) {
            frontMotor.brake();
            return true;
        }

        pros::delay(20);
    }

    // Stop the arm if it takes too long.
    frontMotor.brake();
    return false;
}

// Drives forward by a distance measured in centimetres.
void driveForward(double centimetres) {
    // Set current position as starting point.
    chassis.setPose(0, 0, 0);

    chassis.moveToPoint(
        0,
        centimetres / 2.54, // Convert cm to LemLib's inches.
        2000,               // Up to 2 seconds of movement.
        {.maxSpeed = 35}    // Speed limit.
    );

    chassis.waitUntilDone();
    stopDriving();
}

// Returns 1 for orange, -1 for green, 0 for unknown, or 2 for a sensor error.
int readColor() {
    int proximity = optical_sensor.get_proximity();

    // Ignore errors with the proximity reading.
    if (proximity == PROS_ERR || proximity < 0) {
        return 2;
    }

    double hue = optical_sensor.get_hue();

    if (!std::isfinite(hue) || hue < 0 || hue > 360) {
        return 2;
    }

    // Trial 1: Small lighting changes gave me unknown readings, so I Broadened hue (improved success, fewer output errors)
    if (hue <= 40) {
        return 1;
    }

    if (hue >= 50) {
        return -1;
    }

    return 0;
}

void initialize() {
    pros::lcd::initialize();

    // Measure the sorting motor's position in degrees.
    frontMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);

    // Hold the arm in position when it stops.
    frontMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    optical_sensor.set_led_pwm(100);

    // Set the optical sensor's measurement time to 20 ms.
    optical_sensor.set_integration_time(20);

    chassis.calibrate();
}

void disabled() {}

void competition_initialize() {}

// Runs the repeating sorting routine in autonomus mode.
void autonomous() {
    stopDriving();

    // When the robot starts, it rotates the arm to the left until resistance and sets that as 0 degrees. 
    double rightTarget = 0.0;
    if (!homeArmLeft(rightTarget)) {
        return;
    }

    chassis.setPose(0, 0, 0);

    // Remember the direction the robot should drive.
    double straightHeading = chassis.getPose().theta;

    // Repeat until autonomous ends or an error stops the routine.
    while (true) {
        int distance = distanceSensor.get();

        // Stop if the distance sensor reports an error.
        if (distance == PROS_ERR || distance <= 0) {
            stopDriving();
            pros::lcd::set_text(4, "Distance sensor error");
            return;
        }

        // Keep driving if the block is farther than 300 mm.
        if (distance > 300) {
            // Calculate how far the robot has turned off course.
            double headingError = straightHeading - chassis.getPose().theta;

            // Use the shortest direction to correct the angle.
            while (headingError > 180) headingError -= 360;
            while (headingError < -180) headingError += 360;

            // Small steering correction.
            double correction = headingError * 2;

            // Limit  steering correction.
            if (correction > 15) correction = 15;
            if (correction < -15) correction = -15;

            chassis.arcade(30, correction);
            pros::delay(20);
            continue;
        }

        pros::lcd::print(1, "distance: %d", distance);

        // Stop when the block is within 30 cm.
        stopDriving();
        pros::delay(200);

        int color = 0;
        int previousColor = 0;
        int matches = 0;

        // Wait up to 2 seconds for a consistent colour.
        for (int time = 0; time < 2000; time += 20) {
            int reading = readColor();
            pros::lcd::print(2, "color: %d", reading);

            if (reading != 1 && reading != -1) {
                matches = 0;
                previousColor = 0;

                if (reading == 2) {
                    pros::lcd::set_text(3, "Optical sensor error");
                }
            } else {
                if (reading == previousColor) {
                    matches++;
                } else {
                    matches = 1;
                }

                previousColor = reading;

                // Accept the colour after 5 matching readings.
                if (matches >= 5) {
                    color = reading;
                    break;
                }
            }

            pros::delay(20);
        }

        // Stay stopped if neither colour is recognised.
        // trial 8: changed robot to keep driving fowards if color is not recognized (for example the grey floor)
        // If no color is accepted in 2 seconds, move forward 5 cm and check again on the next loop.
        if (color == 0) {
            pros::lcd::set_text(4, "Unknown colour: moving 5 cm");
          driveForward(5);
          continue;
}

        // Orange hits left. green hits right.
        if (color == 1) {
            pros::lcd::set_text(4, "Orange: wind up right");

            // Wind up opposite to the hitting direction.
            // Move all the way right before driving forward.
            if (!moveArm(rightTarget)) {
                pros::lcd::set_text(4, "Right wind-up failed");
                return;
            }

            // Travel forward 18 cm before hitting.
            driveForward(FORWARD_CM);

            // Swing all the way left to hit the orange block.
            pros::lcd::set_text(4, "Orange: hit left");
            if (!moveArm(ARM_LEFT)) {
                pros::lcd::set_text(4, "Left swing failed");
                return;
            }

            // The arm is already on the left, clear of the sensors.
            pros::delay(250);
        } else {
            pros::lcd::set_text(4, "Green: drive forward");

            // The arm is already on the left, ready to swing right.
            driveForward(FORWARD_CM);

            // Swing all the way right to hit the green block.
            pros::lcd::set_text(4, "Green: hit right");
            if (!moveArm(rightTarget)) {
                pros::lcd::set_text(4, "Right swing failed");
                return;
            }

            pros::delay(250);

            // Return the arm to the left because pointing forward blocks the sensors.
            if (!moveArm(ARM_LEFT)) {
                pros::lcd::set_text(4, "Return left failed");
                return;
            }
        }

        straightHeading = chassis.getPose().theta;
    }
}

void opcontrol() {
    autonomous();
}