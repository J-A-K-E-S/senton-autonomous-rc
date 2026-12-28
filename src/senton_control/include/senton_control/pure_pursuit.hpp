#pragma once

#include "senton_control/bicycle_model.hpp"

struct Point{
    double x;
    double y;
};

Point globalToLocal(
    const VehicleState& vehicle,
    const Point& goal
);