#include "vex.h"

using namespace vex;

using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

double trackWidth = 13;//distance between front and back wheel

controller Controller;

// define your global instances of motors and other devices here

/**
 * Drive Motors
*/

motor LeftA = motor(PORT20, ratio6_1, false);
motor LeftB = motor(PORT19, ratio6_1, true);
motor LeftC = motor(PORT4, ratio6_1, true);
motor_group Left = motor_group(LeftA, LeftB, LeftC);

motor RightA = motor(PORT12, ratio6_1, true);
motor RightB = motor(PORT11, ratio6_1, false);
motor RightC = motor(PORT5, ratio6_1, false);
motor_group Right = motor_group(RightA, RightB, RightC);

// All motors control
motor_group AllMotors = motor_group(LeftA, LeftB, LeftC, RightA, RightB, RightC);


/**
 * Odometry Sensors
*/

//Tracking wheel setup
rotation TrackWheel = rotation(PORT14, true);
rotation HTrack = rotation(PORT9);

// inertial sensor
inertial imu = inertial(PORT6);

// Create tracking wheel objects
TrackingWheel verticalTracking(TrackWheel, 2.75, 1);
TrackingWheel horizontalTracking(HTrack, 2, 1);

// Pass the correct variable names
odomSensors OdometrySensors(verticalTracking, horizontalTracking, imu, Left, Right);

//Drivetrain
smartdrive Chassis = smartdrive(Left, Right, imu, 299.24, 320, 40, mm, 0.6);