#include "vex.h"
using namespace vex;

// Assume Position, Point, and vex::directionType are defined in vex.h

Position GetCurrentPosition() {
    Position currentPosition;
    currentPosition.x = Pos.x; // Assumes Pos is a global or accessible ODEM Position struct
    currentPosition.y = Pos.y;
    currentPosition.heading = Pos.heading;
    return currentPosition;
}


Point cubicBezier(const Point& P0, const Point& P1, const Point& P2, const Point& P3, float t) {
    float oneMinusT = 1 - t;
    float omtSq = oneMinusT * oneMinusT;
    float tSq = t * t;
    
    Point point(
        omtSq * oneMinusT * P0.x + // (1-t)³ * P0.x
        3 * omtSq * t * P1.x +    // 3 * (1-t)² * t * P1.x
        3 * oneMinusT * tSq * P2.x + // 3 * (1-t) * t² * P2.x
        tSq * t * P3.x,           // t³ * P3.x
        
        omtSq * oneMinusT * P0.y + // (1-t)³ * P0.y
        3 * omtSq * t * P1.y +    // 3 * (1-t)² * t * P1.y
        3 * oneMinusT * tSq * P2.y + // 3 * (1-t) * t² * P2.y
        tSq * t * P3.y            // t³ * P3.y
    );
    return point;
}


Point getLookaheadPoint(const Point& P0, const Point& P1, const Point& P2, const Point& P3, 
                        const Position& currentPos, double lookaheadDist, double t_start, double t_step) {
    
    // Start searching from where we left off (t_start)
    for (double t = t_start; t <= 1.0; t += t_step) {
        Point pathPoint = cubicBezier(P0, P1, P2, P3, t);
        
        // Calculate the distance from the robot to this point on the curve
        double distToPath = DistanceToPoint((Pos.x, Pos.y), (pathPoint.x, pathPoint.y));
        
        // If this point is at least the lookahead distance away, return it
        if (distToPath >= lookaheadDist) {
            return pathPoint;
        }
    }
    
    // If we've reached the end of the curve (t=1.0) and haven't hit the lookahead distance,
    // return the endpoint (P3) as the final target.
    return P3;
}


// Finds the t-value (0.0 to 1.0) of the point on the curve closest to currentPos.
double getProjectionT(const Point& P0, const Point& P1, const Point& P2, const Point& P3, 
                      const Position& currentPos, double t_start) {
    
    // Set a search resolution for accuracy vs. speed
    const double SEARCH_RESOLUTION = 0.005; 
    
    double best_t = t_start;
    double minDistSq = INFINITY; 
    
    // Iterate across the segment from the rough starting point (t_start)
    for (double t = t_start; t <= 1.0; t += SEARCH_RESOLUTION) {
        
        Point pathPoint = cubicBezier(P0, P1, P2, P3, t);
        
        // Use squared distance to avoid sqrt calculation, which is slow
        double distSq = pow(currentPos.x - pathPoint.x, 2) + pow(currentPos.y - pathPoint.y, 2);
        
        if (distSq < minDistSq) {
            minDistSq = distSq;
            best_t = t;
        }
    }
    
    return best_t;
}

float Distance(const Position& a, const Point& b) {
    return sqrt(pow(a.x - b.x, 2) + pow(a.y - b.y, 2));
}

void moveToBezier(Point P0, Point P1, Point P2, Point P3, vex::directionType direction) {
    
    // --- 1. CONFIGURATION ---
    const double MIN_SPEED = -100;
    const double MAX_SPEED = 100;
    const double ADVANCE_THRESHOLD = 0.75; // Distance to next bezier point needed to advance 't'
    const double END_TOLERANCE = 0.75;     // Final distance to P3 to break the loop
    
    // --- 2. STATE VARIABLES ---
    double t = 0;
    
    // Heading PID/I/D State
    double kP_h, kI_h, kD_h;
    double integral_h = 0;
    double prevError_h = 0;

    // Distance PD State
    double kP_d, kD_d;
    double prevDistance_d = DistanceToPoint(P0.x, P0.y); // Initialize to distance to P0 (or 0)

    // --- 3. TRAVERSAL LOOP ---
    while (true) {
        
        // --- A. ADAPTIVE CONSTANT (FAPID) TWEAKS ---
        if (t > 0.9) {
            // Decelerate for smooth braking to the end anchor point (P3)
            kP_d = 1.7; kD_d = 0.8;
            kP_h = 0.35; kD_h = 0.75;
            kI_h = 0; // Usually set to 0 for path following
        } else {
            // Main path-following speed
            kP_d = 3.25; kD_d = 1.25;
            kP_h = 0.25; kD_h = 1.0; 
            kI_h = 0; // Assuming I is only used for static turns, keep at 0 here.
        }

        // -----------------------------------------------------------------
        // B. CALCULATE TARGET, ERRORS, and DERIVATIVES
        // -----------------------------------------------------------------
        
        Point BezCordinate = cubicBezier(P0, P1, P2, P3, t);
        
        // --- Distance Error & Derivative ---
        double distance_to_target = DistanceToPoint(BezCordinate.x, BezCordinate.y);
        double derivative_d = distance_to_target - prevDistance_d;
        
        // --- Heading Error & Derivative ---
        double targetHeading = HeadingToPoint(BezCordinate.x, BezCordinate.y);
        
        // Reverse Logic: Adjust target heading by 180 degrees
        if (direction == reverse) targetHeading = fmod(targetHeading + 180.0, 360.0);
        
        double error_h = imu.rotation(deg) - targetHeading;

        // Normalize heading error (-180 to 180 degrees)
        if (error_h > 180) error_h -= 360; 
        else if (error_h < -180) error_h += 360; 

        double derivative_h = error_h - prevError_h;
        integral_h += error_h;


        // -----------------------------------------------------------------
        // C. CALCULATE OUTPUTS (MOTOR POWER)
        // -----------------------------------------------------------------

        // Base Speed (Distance Control: PD)
        double baseSpeed = distance_to_target * kP_d + derivative_d * kD_d;
        
        // Heading Correction (Steering Control: PID/PD)
        double output_h = kP_h * error_h + kI_h * integral_h + kD_h * derivative_h;
        
        // Clamp base speed and apply reverse factor
        baseSpeed = fmax(fmin(baseSpeed, MAX_SPEED), MIN_SPEED);

        if (direction == reverse) {
            baseSpeed = -baseSpeed;
        }

        // Adjust motor speeds
        double leftSpeed = fmax(fmin(baseSpeed - output_h, 100), -100);
        double rightSpeed = fmax(fmin(baseSpeed + output_h, 100), -100);

        // -----------------------------------------------------------------
        // D. APPLY POWER, ADVANCE T, and UPDATE STATE
        // -----------------------------------------------------------------
        
        Left.spin(forward, leftSpeed, pct);
        Right.spin(forward, rightSpeed, pct);

        // Update previous state variables for the next iteration
        prevError_h = error_h;
        prevDistance_d = distance_to_target; 

        // Advance 't' (Lookahead logic: only advance the target point if we are close to the current target)
        if (t < 1.0 && fabs(distance_to_target) <= ADVANCE_THRESHOLD) {
            t = t + 10;
        }

        // Break condition check: Check distance to final endpoint (P3) once the curve is traversed
        if (t >= 1.0 && fabs(DistanceToPoint(P3.x, P3.y)) <= END_TOLERANCE) {
            break;
        }
        
        vex::task::sleep(20); 
    }

    // Stop motors
    Left.stop(hold);
    Right.stop(hold);
}

void PPToBezier(Point P0, Point P1, Point P2, Point P3, double frequency, vex::directionType direction) {
    
   // --- CONFIGURATION ---
    const double LOOKAHEAD_DISTANCE = 15.0; //  Crucial parameter: tune this (10-25 inches) for smoothness vs. accuracy.
    const double BASE_SPEED = 60.0;         // Max speed percentage
    const double END_TOLERANCE = 1.0;       // Final stopping tolerance (inches)
    const double VELOCITY_KP = 1.5;         // P-gain for slowing down near P3
    const double STEERING_KP = 2.5;         // Conversion factor from Curvature to Motor Differential
    
    // --- STATE VARIABLES ---
    double t_traversed = 0; 
    
    // Factor for direction: 1.0 for forward, -1.0 for reverse
    const double direction_factor = (direction == reverse) ? -1.0 : 1.0; 

    while (true) {
        Position currentPos = GetCurrentPosition();
        
        // 1. **ROBUST TRACKING VIA PROJECTION**
        // Find the t-value of the point closest to the robot. Start search slightly behind current t.
        double t_search_start = fmax(0.0, t_traversed - 0.05); 
        t_traversed = getProjectionT(P0, P1, P2, P3, currentPos, t_search_start);

        // 2. Find the Lookahead Point (PL)
        // Search along the curve starting from t_traversed until we find a point L_d distance away.
        Point PL = P3; // Default to P3 if no better point is found (e.g., at the very end)
        double lookahead_t = t_traversed;
        
        // Step along the curve using the path's 'frequency' increment
        while (lookahead_t <= 1.0) {
            Point pathPoint = cubicBezier(P0, P1, P2, P3, lookahead_t);
            if (Distance(currentPos, pathPoint) >= LOOKAHEAD_DISTANCE) {
                PL = pathPoint;
                break;
            }
            lookahead_t += frequency; 
        }
        
        // 3. Calculate Curvature (Kappa) and Steering Angle
        
        // Angle between the robot's current heading and the vector to PL
        double targetAngle = HeadingToPoint(PL.x, PL.y);
        double alpha = targetAngle - currentPos.heading;

        // Normalize angle difference (-180 to 180)
        if (alpha > 180) alpha -= 360; 
        else if (alpha < -180) alpha += 360; 

        // Pure Pursuit Curvature Formula (alpha must be in radians)
        double alpha_rad = alpha * M_PI / 180.0; 
        double curvature = (2.0 * sin(alpha_rad)) / LOOKAHEAD_DISTANCE;
        
        // Steering Correction: Proportional to curvature
        double output_steer = curvature * STEERING_KP; 

        // 4. Velocity Control and Direction Application
        
        // P-controller to slow down near P3
        double distToP3 = DistanceToPoint(P3.x, P3.y);
        double driveSpeedMagnitude = fmax(fmin(distToP3 * VELOCITY_KP, BASE_SPEED), 10.0);
        
        // Apply the direction factor to the base speed
        double baseSpeed = driveSpeedMagnitude * direction_factor; 

        // If reversing, the steering effect must be inverted.
        double steeringCorrection = output_steer * direction_factor; 

        // 5. Apply Motor Power (Motor Mixing)
        double leftSpeed = baseSpeed - steeringCorrection;
        double rightSpeed = baseSpeed + steeringCorrection;

        // Clamp speeds between -100 and 100
        leftSpeed = fmax(fmin(leftSpeed, 100), -100);
        rightSpeed = fmax(fmin(rightSpeed, 100), -100);

        Left.spin(forward, leftSpeed, pct);
        Right.spin(forward, rightSpeed, pct);

        // 6. Break Condition
        // Use the projected t_traversed and final distance to P3
        if (t_traversed >= 1.0 && fabs(distToP3) <= END_TOLERANCE) {
            break;
        }
        
        vex::task::sleep(20);
    }

    // Stop motors
    Left.stop(hold);
    Right.stop(hold);
}