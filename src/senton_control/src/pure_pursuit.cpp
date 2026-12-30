#include <cmath>
#include "senton_control/pure_pursuit.hpp"
#include <optional>

Point globalToLocal(
    const VehicleState& vehicle,
    const Point& goal
){
    Point local{};

    const double dx = goal.x - vehicle.x;
    const double dy = goal.y - vehicle.y;


    local.x = dx*std::cos(vehicle.theta) + dy*std::sin(vehicle.theta);
    local.y = (-dx)*std::sin(vehicle.theta) + dy*std::cos(vehicle.theta);
    return local;
}
std::optional<double> calculateCurvature(
    const Point& local_goal
){
    const double epsilon = 1e-9; 
    const double distance_squared = local_goal.x * local_goal.x + local_goal.y * local_goal.y;
    if (distance_squared <= epsilon) {
        return std::nullopt;
    }
    else {
        double curvature = 2.0 * local_goal.y / distance_squared;
        return curvature;
    }    

}
double calculateSteeringAngle(
    const double curvature,
    const double wheelbase
){
    double steering_angle = std::atan(wheelbase * curvature);
    return steering_angle;  
}
