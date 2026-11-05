#include <iostream>
#include "senton_control/bicycle_model.hpp"

int main() {
    VehicleState initial_state {1.0, 2.0,0.0 };   
    std::cout << initial_state.x << ", " << initial_state.y << ", " << initial_state.theta << std::endl;
    double velocity = 2.0;
    double steering_angle = 0.0;
    double dt = 0.1; 
   
   
    VehicleState current_state = initial_state;
    for (int i =1; i < 6; i++) {
        VehicleState next_state = euler_step(current_state, velocity, steering_angle, dt);
        current_state = next_state;
        std::cout << "Step" << i << ": " 
        << current_state.x << ", " 
        << current_state.y << ", " 
        << current_state.theta 
        << std::endl;
    
}
    return 0;
}