#include <cmath>
#include "senton_control/pure_pursuit.hpp"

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