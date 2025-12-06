#include "vex.h"

#include "vex.h"
using namespace vex;
Position Pos; //structure to hold robot position

// Robot position
double EncoderPos;
double HEncoderPos;
double EncoderPosPrev = 0;
double HEncoderPosPrev = 0;

bool Debugging = false;


void SetGPS(double x, double y, double heading){
    OdometrySensors.imu.setRotation(heading, deg);
    OdometrySensors.imu.setHeading(heading, deg);
    Pos.x = x;
    Pos.y = y;
    Pos.heading = heading;
}

//Multitask to track odom
int updateOdometry() {
    while (true) {
        // Get the current heading in radians
        double heading = degreesToRadians(OdometrySensors.imu.heading(deg)); 
        
        // Get current encoder values
        double EncoderPos = OdometrySensors.verticalTracking.rotationSensor.position(turns);
        double HEncoderPos = OdometrySensors.horizontalTracking.rotationSensor.position(turns);
        
        // Calculate the change in encoder values
        double DisTraveled = (EncoderPos - EncoderPosPrev) * (OdometrySensors.verticalTracking.wheelSize * OdometrySensors.verticalTracking.gearRatio) * M_PI;
        double HDisTraveled = (HEncoderPos - HEncoderPosPrev) * (OdometrySensors.horizontalTracking.wheelSize * OdometrySensors.horizontalTracking.gearRatio) * M_PI;
        
        // Update previous encoder values
        EncoderPosPrev = EncoderPos;
        HEncoderPosPrev = HEncoderPos;

        // Update position for both straight and turning motion
        Pos.y += DisTraveled * cos(heading) - HDisTraveled * sin(heading);
        Pos.x += DisTraveled * sin(heading) + HDisTraveled * cos(heading);
        
        // Update the robot's heading
        Pos.heading = OdometrySensors.imu.heading(degrees);
    }
    return 0;
}