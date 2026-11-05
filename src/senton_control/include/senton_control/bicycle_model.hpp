#pragma once

struct VehicleState {
    double x;      // Position in the x-direction
    double y;      // Position in the y-direction
    double theta;  // Orientation angle (in radians) 
   
};
VehicleState euler_step(
    VehicleState state, 
    double velocity,
    double steering_angle,
    double dt
);