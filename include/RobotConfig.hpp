#pragma once
#include "vex.h"

using namespace vex;

extern competition Competition;

using signature = vision::signature;

extern brain Brain;

extern double trackWidth;
extern controller Controller;

//Motors
extern motor LeftA;
extern motor LeftB;
extern motor LeftC;
extern motor_group Left;

extern motor RightA;
extern motor RightB;
extern motor RightC;
extern motor_group Right;

extern motor_group AllMotors;

//Tracking wheel setup
extern rotation TrackWheel;
extern rotation HTrack;

// Odom setup
extern TrackingWheel verticalTracking;
extern TrackingWheel horizontalTracking;
extern odomSensors OdometrySensors;

// inertial sensor
extern inertial imu;

extern smartdrive Chassis;