#include <iostream>
#include <cmath>
#include <cassert>
#include <numbers>

#include "senton_control/pure_pursuit.hpp"

int main(){
    constexpr double tolerance = 1e-9;
    VehicleState vehicle{2.0, 3.0,0.0};
    Point goal{2.8, 2.6};

    Point local = globalToLocal(vehicle,goal);

    assert(std::abs(local.x - 0.8) < tolerance);
    assert(std::abs(local.y - (-0.4)) < tolerance);

    vehicle.theta = std::numbers::pi / 2.0;
    local = globalToLocal(vehicle, goal);
    assert(std::abs(local.y - (-0.8)) < tolerance);
    assert(std::abs(local.x - (-0.4)) < tolerance);


    std::cout << "All test passed\n";
    
    return 0;
}