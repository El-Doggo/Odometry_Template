#include "vex.h"
using namespace vex;

void Calibrate(){
    std::cout << std::endl;
    std::cout << std::endl;

    std::cout << "Initializing ..." << std::endl;
    
    // Acutally calibrate sensors here
    OdometrySensors.verticalTracking.rotationSensor.resetPosition();
    OdometrySensors.horizontalTracking.rotationSensor.resetPosition();
    OdometrySensors.imu.calibrate();
    Brain.Screen.print("Calibrating!");
    while(OdometrySensors.imu.isCalibrating()){wait(10, msec);}
    Brain.Screen.clearScreen();
    
    std::cout << std::endl;
    std::cout << "IMU callibrated!" << std::endl;
    //Print wheel stats n stuff
    std::cout << "Tracking Wheels:" << std::endl;
    if(!OdometrySensors.verticalTracking.rotationSensor.installed()) std::cout << "vertical tracking not found!" << std::endl;
    else { //Display current settings for wheel
        std::cout << "Vertical Wheel Size: " << OdometrySensors.verticalTracking.wheelSize <<
        " Vertical Tracking Gear Ratio: " << OdometrySensors.verticalTracking.gearRatio << std::endl;
    }

    if(!OdometrySensors.horizontalTracking.rotationSensor.installed()) std::cout << "horizontal tracking not found!" << std::endl;
    else {
        std::cout << "Horizontal Wheel Size: " << OdometrySensors.horizontalTracking.wheelSize <<
        " Horizontal Tracking Gear Ratio: " << OdometrySensors.horizontalTracking.gearRatio << std::endl;
    }

    std::cout << std::endl;
    
}

//////////////////////////////////////////////////////////////
/*                                                          */
/*                     Turning Functions                    */
/*                                                          */
//////////////////////////////////////////////////////////////

void turnInertial(double targetAngle){
    /**
     * Fuzzy Adaptive Proportional Intergral Derivative
     * Summary: Adjusts PID values while error continues to get closer to 0
     */
    //Values higher = speed
    //Values lower = accuracy
    double kP = 1;
    double kI = 0.0;
    double kD = 1;

    double error = 0, integral = 0, derivative = 0, prevError = 0;
    double leftVel;
    double rightVel;

    //Start a timer for turns
    timer MovementTimer;
    while(MovementTimer < 1350){
        //FAPID
        if (fabs(error) < 12){
            kP = 0.6;
            kI = 0.0;
            kD = 5;
        }

        // Get current angle and wrap it to [0, 360) if needed
        double currentAngle = OdometrySensors.imu.rotation(deg);
        currentAngle = fmod(currentAngle, 360); // Ensure angle is within 0-360
        if (currentAngle < -1) currentAngle += 360; // Handle negative angles
    
        error = targetAngle - currentAngle;
        integral += error;
        derivative = error - prevError;
        
        // Normalize heading to differ left and right turns
        while (error > 180) error =  error - 360;
        while (error < -180) error = error + 360;

        leftVel = kP * error + kI * integral + kD * derivative;
        rightVel = -leftVel;

        OdometrySensors.LeftGroup.spin(forward, leftVel, pct);
        OdometrySensors.RightGroup.spin(forward, rightVel, pct);

        prevError = error;

        if (fabs(error) < 0.5){
            break;
        }
        vex::task::sleep(2);
      }
      OdometrySensors.LeftGroup.stop(hold);
      OdometrySensors.RightGroup.stop(hold);
}

//////////////////////////////////////////////////////////////
/*                                                          */
/*                      Drive Functions                     */
/*                                                          */
//////////////////////////////////////////////////////////////
void DriveFor(double targetDis, double targetHeading){
    // PID constants for heading control
    double kP_heading = 0.7;
    double kI_heading = 0;
    double kD_heading = 0.7;

    // PID constants for distance control
    double kP_distance = 4.0; // Proportional constant for slowing down
    double kD_distance = 2.0;

    // Initialize PID variables
    double error_heading = 0, integral_heading = 0, derivative_heading = 0, prevError_heading = 0;
    double output_heading;
    double prevDis = 0, derivative_distance = 0;

    // Starting encoder value
    double StartEncoderVal = OdometrySensors.verticalTracking.rotationSensor.position(turns);
    const double minSpeed = -100; // Minimum speed
    const double maxSpeed = 100; // Maximum speed limit

    // Timeout after 1.875 secs
    timer MovementTracker;

    while (MovementTracker.time(msec) < 1875) {
        // Convert Encoder distance to inches
        double DisTrav = (OdometrySensors.verticalTracking.rotationSensor.position(turns) - StartEncoderVal) * 
        OdometrySensors.verticalTracking.wheelSize * M_PI;

        // Calculate heading error
        error_heading = OdometrySensors.imu.angle(deg) - targetHeading;

        // determine for left and right stabilaztion
        while (error_heading > 180) error_heading =  error_heading - 360;
        while (error_heading < -180) error_heading = error_heading + 360;

        // Now you can proceed with your usual PID control using the normalized error
        integral_heading += error_heading;
        derivative_heading = error_heading - prevError_heading;


        // PID output for heading correction
        output_heading = kP_heading * error_heading + kI_heading * integral_heading + kD_heading * derivative_heading;

        // Calculate remaining distance and determine speed
        double remainingDis = targetDis - DisTrav;
        derivative_distance = remainingDis - prevDis;
        double baseSpeed = remainingDis * kP_distance + kD_distance * derivative_distance;

        // Adjust PID constants for close distance
        if (fabs(remainingDis) < 12) {
            kP_heading = 0.75;
            kD_heading = 0.45;
            kP_distance = 3.3;
            kD_distance = 3;
        } else { //Base settings
            kP_heading = 0.875;
            kD_heading = 0.75;
            kP_distance = 3.65;
            kD_distance = 4;
        }

        // Clamp base speed
        baseSpeed = fmax(fmin(baseSpeed, maxSpeed), minSpeed);
        
        // Adjust motor speeds based on heading output
        double leftSpeed = baseSpeed - output_heading;
        double rightSpeed = baseSpeed + output_heading;

        // Ensure motor speeds are within valid range
        leftSpeed = fmax(fmin(leftSpeed, maxSpeed), minSpeed);
        rightSpeed = fmax(fmin(rightSpeed, maxSpeed), minSpeed);

        // Spin motors
        OdometrySensors.LeftGroup.spin(forward, leftSpeed, pct);
        OdometrySensors.RightGroup.spin(forward, rightSpeed, pct);

        // Update previous error and distance
        prevError_heading = error_heading;
        prevDis = remainingDis;

        // Debug output
        // std::cout << "Distance traveled: " << DisTrav << " Remaining distance: " << remainingDis << std::endl;

        // Check if the target distance has been reached
        if (fabs(remainingDis) <= 0.2) {
            break;
        }
        vex::task::sleep(2);
    }

    // Stop the motors
    OdometrySensors.LeftGroup.stop(hold);
    OdometrySensors.RightGroup.stop(hold);
}

//////////////////////////////////////////////////////////////
/*                                                          */
/*                Odometry Movement Functions               */
/*                                                          */
//////////////////////////////////////////////////////////////

//Turn to a point
void TurnTo(double targetX, double targetY, vex::directionType direction) {
    
    // Calculate the heading to the target coordinates
    double heading = HeadingToPoint(targetX, targetY);
    
    // Adjust the heading for reverse direction if needed
    //std::cout << "HeadingTo:" << targetX << ", " << targetY << ": " << heading << std::endl;
    if (direction == reverse) {
        heading += 180;
    }
    heading = fmod(heading, 360);
    
    // Turn the robot to face the calculated heading
    turnInertial(heading); // Assuming the turnInertial function is defined elsewhere
}

void MoveTo(double targetx, double targety, vex::directionType direction){
    //turn first
    TurnTo(targetx, targety, direction);
    wait(100, msec);
    //Drive to target
    //find the edges of triangle
    double distance = DistanceToPoint(targetx, targety);
    double head = HeadingToPoint(targetx, targety);
    if (direction == reverse) head += 180;
    head = fmod(head, 360);

    //std::cout << "Distance: " << distance << std::endl;
    //drive in reverse if the direction is reverse
    //drive for hypotenuse
    DriveFor(direction == forward ? distance : -distance);
}

void SwerveToPoint(double targetx, double targety, double heading, vex::directionType direction){
    //Drive to target
    //find the edges of triangle
    double distance = DistanceToPoint(targetx, targety);

    //drive in reverse if the direction is reverse
    //drive for hypotenuse
    if(direction == reverse) heading = heading + 180;
    if (heading > 360) heading = heading - 360;

    DriveFor(direction == forward ? distance : -distance);
}

void MoveToPoint(double targetx, double targety, vex::directionType direction){
    // PID Constants
    double kP_heading;
    double kI_heading;
    double kD_heading;
    
    double kP_distance;
    double kD_distance;

    // Variables for PID control
    double error_heading = 0, integral_heading = 0, derivative_heading = 0, prevError_heading = 0;
    double output_heading;
    double prevDistance = 0, derivative_distance = 0;

    const double minSpeed = -100;
    const double maxSpeed = 100;

    while (true) {
        // Calculate current distance to target
        double distance_to_target = DistanceToPoint(targetx, targety);

        // FAPID adjustments for distance control (same as before)
        if(direction == forward){
            if (fabs(distance_to_target) < 10){
                kP_distance = 1.35;
                kD_distance = 0.85;
                kP_heading = 0.45;
                kD_heading = 0.75;
            } else { //default PID constants
                kP_distance = 3;
                kD_distance = 1.25;
                kP_heading = 1.65;
                kI_heading = 0;
                kD_heading = 1; 
            }
        } else { //if running in reverse (usually to pickup a goal)}
            if (fabs(distance_to_target) < 10){
                kP_distance = 2.5;
                kD_distance = 0.9;
                kP_heading = .8;
                kD_heading = 1;
            } else { //default PID constants
                kP_distance = 3;
                kD_distance = 1.25;
                kP_heading = 1.75;
                kI_heading = 0;
                kD_heading = 1; 
            }
        }

        // Calculate target heading (from the target point)
        double targetHeading = HeadingToPoint(targetx, targety);

        // Adjust target heading if moving in reverse
        if (direction == reverse) targetHeading += 180;
        targetHeading = fmod(targetHeading, 360);  // Normalize to 0-360 degrees

        // Calculate heading error
        error_heading = OdometrySensors.imu.rotation(deg) - targetHeading;

        // Normalize the heading error to the range -180 to +180 degrees
        if (error_heading > 180) {
            error_heading -= 360;  // Wrap error to the negative range
        } else if (error_heading < -180) {
            error_heading += 360;  // Wrap error to the positive range
        }


        // Now you can proceed with your usual PID control using the normalized error
        integral_heading += error_heading;
        derivative_heading = error_heading - prevError_heading;


        // PID output for heading correction
        output_heading = kP_heading * error_heading + kI_heading * integral_heading + kD_heading * derivative_heading;

        // Distance PID control
        derivative_distance = distance_to_target - prevDistance;
        double baseSpeed = distance_to_target * kP_distance + kD_distance * derivative_distance;


        // Clamp base speed
        baseSpeed = fmax(fmin(baseSpeed, maxSpeed), minSpeed);

        // Reverse logic: If reverse is true, invert the speed
        if (direction == reverse) {
            baseSpeed = -baseSpeed;
        }

        // Adjust motor speeds based on heading correction
        double leftSpeed = fmax(fmin(baseSpeed - output_heading, 100), -100);
        double rightSpeed = fmax(fmin(baseSpeed + output_heading, 100), -100);

        // Spin motors
        OdometrySensors.LeftGroup.spin(forward, leftSpeed, pct);
        OdometrySensors.RightGroup.spin(forward, rightSpeed, pct);

        // Update previous errors and distances
        prevError_heading = error_heading;
        prevDistance = distance_to_target;

        // Break if close to target
        if (fabs(distance_to_target) <= 0.75) {
            break;
        }
    }

    // Stop motors
    OdometrySensors.LeftGroup.stop(hold);
    OdometrySensors.RightGroup.stop(hold);
}