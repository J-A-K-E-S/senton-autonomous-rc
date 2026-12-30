#pragma once
#include <optional>
#include "senton_control/bicycle_model.hpp"

struct Point{
    double x;
    double y;
};

Point globalToLocal(
    const VehicleState& vehicle,
    const Point& goal
);
std::optional<double> calculateCurvature(
    const Point& local_goal
);
double calculateSteeringAngle(
    const double curvature,
    const double wheelbase
);
std::optional<Point>findLookaheadPoint(
    const Point& waypoint_a,
    const Point& waypoint_b,
    double lookahead_distance
);