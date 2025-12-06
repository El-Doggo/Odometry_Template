#include "vex.h"

double degreesToRadians(double input){return input * M_PI/180;}
double RadiansToDegrees(double input){return input * 180/ M_PI;}

double DistanceToPoint(double targetX, double targetY){
    //find the edges of triangle
    double Yoffset = targetY - Pos.y; //A
    double Xoffset = targetX - Pos.x; //B

    //Pythag for hypotenuse
    return sqrt((Yoffset*Yoffset) + (Xoffset*Xoffset)); // C = √(A² + B²)
}

double HeadingToPoint(double targetX, double targetY) {
    // Calculate the offsets
    double Yoffset = targetY - Pos.y;
    double Xoffset = targetX - Pos.x;

    // Debugging output to verify the offsets
    //std::cout << "X Offset: " << Xoffset << ", Y Offset: " << Yoffset << std::endl;
    
    // Calculate the heading angle using atan2
    double headingRadians = atan2(Xoffset, Yoffset);
    
    // Convert radians to degrees
    double headingDegrees = RadiansToDegrees(headingRadians);
    
    // Ensure the heading angle falls within the range [0, 360) degrees
    double normalizedHeading = fmod((headingDegrees + 360), 360);
    
    return normalizedHeading;
}
