#pragma once
#include "vex.h"
using namespace vex;
//Global variables
extern bool Debugging;

/**
 * @brief Multitask to update odometry system
 */
int updateOdometry();

//////////////////////////////////////////////////////////////
/*                                                          */
/*                         Structs                          */
/*                                                          */
//////////////////////////////////////////////////////////////

// Struct to hold coordinates
struct Point {
    double x;
    double y;

    Point(double x, double y) : x(x), y(y) {}
};

// Tracking wheel setup for odometry use
struct TrackingWheel {
    vex::rotation& rotationSensor;
    double wheelSize;
    double gearRatio;

    /**
     * @brief Constructor for tracking wheels
     * @param rotationSensor Rotation Sensor input
     * @param wheelSize Wheel diameter
     * @param gearRatio If the wheel is on a gear ratio (If there is no ratio, use 1)
     */
    TrackingWheel(vex::rotation& rotationSensor, double wheelSize, double gearRatio) 
        : rotationSensor(rotationSensor), wheelSize(wheelSize), gearRatio(gearRatio) {}
};

// Sensor setup for odometry use
struct odomSensors {
    TrackingWheel verticalTracking;
    TrackingWheel horizontalTracking;
    vex::inertial& imu;
    vex::motor_group& LeftGroup;
    vex::motor_group& RightGroup;

    /**
     * @brief Constructor for odomSensors
     * @param verticalTracking Vertical tracking wheel
     * @param horizontalTracking Horizontal tracking wheel
     * @param imu Inertial sensor reference
     * @param LeftGroup Left drive motors
     * @param RightGroup Right drive motors
     */
    odomSensors(const TrackingWheel& verticalTracking, const TrackingWheel& horizontalTracking, 
                vex::inertial& imu, vex::motor_group& LeftGroup, vex::motor_group& RightGroup) 
        : verticalTracking(verticalTracking), horizontalTracking(horizontalTracking), 
          imu(imu), LeftGroup(LeftGroup), RightGroup(RightGroup) {}
};


void moveToBezier(Point P0, Point P1, Point P2, Point P3, vex::directionType direction = vex::directionType::fwd);

/**
 * @brief Path follower for the website port
 */
void followPath(std::string FileName);
//////////////////////////////////////////////////////////////
/*                                                          */
/*                   Calculation Functions                  */
/*                                                          */
//////////////////////////////////////////////////////////////

/**
 * @brief Conversion functions
 * @returns calculated unit
*/
double degreesToRadians(double input);
double RadiansToDegrees(double input);

/**
 * @brief Get the distance from current position to target
 * @returns Distance to point IN INCHES
 */
double DistanceToPoint(double targetX, double targetY);

/**
 * @brief Get the angle required to get to point
 * @returns Angle to point IN DEGREES
 */
double HeadingToPoint(double targetX, double targetY);

//////////////////////////////////////////////////////////////
/*                                                          */
/*                    Structs/Classes                       */
/*                                                          */
//////////////////////////////////////////////////////////////

/**
 * @brief Structure to hold robot x, y and heading
*/
struct Position{
    double x;
    double y;
    double heading;
};

extern Position Pos;


//////////////////////////////////////////////////////////////
/*                                                          */
/*           Movement and other void functions              */
/*                                                          */
//////////////////////////////////////////////////////////////

/**
 * @brief Calibrate sensors (run during pre-auto or before main functions)
 */
void Calibrate();

/**
 * @brief Set the robots position
*/
void SetGPS(double x, double y, double heading);

/**
 * @brief Turn to a specific heading
 * @param targetAngle Heading to turn to
 */
void turnInertial(double targetAngle);

/**
 * @brief Drive for a certain Amount
 * @param targetDis Distance to travel to in Inches
 * @param targetHeading PID Loop to correct robot heading while robot drives
 */
void DriveFor(double targetDis, double targetHeading = Pos.heading);

void SwerveToPoint(double targetx, double targety, double heading, vex::directionType direction = vex::directionType::fwd);
//////////////////////////////////////////////////////////////
/*                                                          */
/*              Odomertry movement functions                */
/*                                                          */
//////////////////////////////////////////////////////////////

/**
 * @brief Turn To specific coordinate on field
 * @param targetx Target X value on field
 * @param targety Target Y value on field
 * @param direction Face the target backwards or forwards
*/
void TurnTo(double targetx, double targety, vex::directionType direction = vex::directionType::fwd);

/**
 * @brief Move To specific coordinate on field (turns automatically)
 * @param targetx Target X value on field
 * @param targety Target Y value on field
 * @param direction Drive to the target backwards or forwards
 * @param SecondaryCondition Automatically stop the code if a certain requirement is met
*/
void MoveTo(double targetx, double targety, vex::directionType direction = vex::directionType::fwd);
void MoveToPoint(double targetx, double targety, vex::directionType direction = vex::directionType::fwd);

/**
 * @brief Move to coordinates based on Bezier curve
 * @param P0 Start position
 * @param P1 Control 1
 * @param P2 Control 2
 * @param P3 Endpoint
 * @param frequency how 
 */
void PPToBezier(Point P0, Point P1, Point P2, Point P3, double frequency);
void moveToBezier(Point P0, Point P1, Point P2, Point P3, vex::directionType direction);