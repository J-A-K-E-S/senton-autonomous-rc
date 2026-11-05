#include <cmath>
#include "senton_control/bicycle_model.hpp"

VehicleState euler_step(
    VehicleState state, 
    double velocity,
    double steering_angle,
    double dt
    
) {
    VehicleState new_state{};
    const double wheelbase = 0.327;
    new_state.x = state.x + velocity * std::cos(state.theta)* dt;
    new_state.y = state.y + velocity * std::sin(state.theta)* dt;
    new_state.theta = state.theta + (velocity / wheelbase) * std::tan(steering_angle) * dt;
    return new_state;
};