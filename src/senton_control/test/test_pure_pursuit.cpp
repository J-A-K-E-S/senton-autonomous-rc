#include "senton_control/pure_pursuit.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>
#include <optional>

namespace {

constexpr double tolerance = 1e-9;
constexpr double wheelbase = 0.327;  // metres
constexpr double notebook_tolerance = 1e-5;
void testGlobalToLocal()
{
    VehicleState vehicle{2.0, 3.0, 0.0};
    const Point goal{2.8, 2.6};

    const Point local = globalToLocal(vehicle, goal);
    assert(std::abs(local.x - 0.8) < tolerance);
    assert(std::abs(local.y + 0.4) < tolerance);

    vehicle.theta = std::numbers::pi / 2.0;
    const Point rotated = globalToLocal(vehicle, goal);
    assert(std::abs(rotated.x + 0.4) < tolerance);
    assert(std::abs(rotated.y + 0.8) < tolerance);
}

void testCurvature()
{
    const auto straight = calculateCurvature(Point{0.8, 0.0});
    assert(straight.has_value());
    assert(std::abs(straight.value()) < tolerance);

    const auto left = calculateCurvature(Point{0.8, 0.4});
    assert(left.has_value());
    assert(std::abs(left.value() - 1.0) < tolerance);

    const auto right = calculateCurvature(Point{0.8, -0.4});
    assert(right.has_value());
    assert(std::abs(right.value() + 1.0) < tolerance);

    // A target at the rear axle has no defined curvature.
    assert(calculateCurvature(Point{0.0, 0.0}) == std::nullopt);
}

void testSteeringAngle()
{
    // Expected angles in radians for the SENTON's 0.327 m wheelbase.
    constexpr double unit_curvature_angle = 0.316039765863;

    const double straight = calculateSteeringAngle(0.0, wheelbase);
    const double left = calculateSteeringAngle(1.0, wheelbase);
    const double right = calculateSteeringAngle(-1.0, wheelbase);

    assert(std::abs(straight) < tolerance);
    assert(std::abs(left - unit_curvature_angle) < tolerance);
    assert(std::abs(right + unit_curvature_angle) < tolerance);

    const double reference = calculateSteeringAngle(0.790570080085, wheelbase);
    assert(std::abs(reference - 0.252977913293) < tolerance);
}

void testSteeringFromLocalGoal()
{
    // The hand-calculated curvature and angle are rounded to five decimal places.

    const Point local_goal{0.758946, 0.252982};

    const auto curvature = calculateCurvature(local_goal);
    assert(curvature.has_value());
    assert(std::abs(curvature.value() - 0.79057) < notebook_tolerance);

    const double steering_angle = calculateSteeringAngle(curvature.value(), wheelbase);
    assert(std::abs(steering_angle - 0.25298) < notebook_tolerance);
}

void testFindLookaheadPoint()
{
    const Point waypoint_a{0.6, 0.2};
    const Point waypoint_b{0.9, 0.3};
    constexpr double lookahead_distance = 0.8;

    const auto target = findLookaheadPoint(waypoint_a, waypoint_b, lookahead_distance);
    assert(target.has_value());
    assert(std::abs(target.value().x - 0.758946) < notebook_tolerance);
    assert(std::abs(target.value().y - 0.252982) < notebook_tolerance);

    // Reversing this segment selects the other root at the same point.
    const auto reversed = findLookaheadPoint(waypoint_b, waypoint_a, lookahead_distance);
    assert(reversed.has_value());
    assert(std::abs(reversed.value().x - target.value().x) < tolerance);
    assert(std::abs(reversed.value().y - target.value().y) < tolerance);

    // Identical waypoints give a segment of zero length.
    const auto identical = findLookaheadPoint(waypoint_a, waypoint_a, lookahead_distance);
    assert(identical == std::nullopt);

    // The entire line at y = 1.0 lies outside the 0.8 m circle.
    const auto missed_circle = findLookaheadPoint(
        Point{0.5, 1.0}, Point{1.0, 1.0}, lookahead_distance);
    assert(missed_circle == std::nullopt);

    // The line crosses at x = +/-0.8, but the segment starts at x = 1.0.
    const auto outside_segment = findLookaheadPoint(
        Point{1.0, 0.0}, Point{1.5, 0.0}, lookahead_distance);
    assert(outside_segment == std::nullopt);
}
void testNearestWaypoint()
{
    const VehicleState car{1.0, 2.0, 0.0};

    const std::vector<Point> path{
        {0.0, 0.0},
        {1.0, 0.0},
        {1.0, 1.5},
        {2.0, 2.0}
    };

    assert(findNearestWaypoint(car, path) == 2);
}
void testTargetPoint()
{
    const std::vector<Point> path{
        {3.0, 1.0},
        {3.0, 3.0},
        {-1.0, 3.0},
        {-1.0, 1.0},
        {1.0, 1.0}
    };

    // The forward target lies between the last and first waypoints.
    const VehicleState car{1.0, 1.0, 0.0};

    const auto target = findTargetPoint(car, path, 0.8);

    assert(target.has_value());
    assert(std::abs(target.value().x - 0.8) < tolerance);
    assert(std::abs(target.value().y) < tolerance);

    // Vehicle outside the lookahead range.
    const VehicleState off_track{1.0, 5.0, 0.0};

    assert(!findTargetPoint(off_track, path, 0.8).has_value());
}
void testSteeringSaturation()
{
    constexpr double max_steering_angle = 0.40;

    const double within_positive_limit = limitSteeringAngle(0.20,max_steering_angle);
    const double outside_positive_limit = limitSteeringAngle(0.42, max_steering_angle);
    const double within_negative_limit = limitSteeringAngle(-0.35, max_steering_angle);
    const double outside_negative_limit = limitSteeringAngle(-0.65, max_steering_angle);

    assert(std::abs(within_positive_limit - 0.20) < tolerance);
    assert(std::abs(outside_positive_limit - max_steering_angle) < tolerance);
    assert(std::abs(within_negative_limit - (-0.35)) < tolerance);
    assert(std::abs(outside_negative_limit - (-max_steering_angle)) < tolerance);

}

}  // namespace

int main()
{
    testGlobalToLocal();
    testCurvature();
    testSteeringAngle();
    testSteeringFromLocalGoal();
    testFindLookaheadPoint();
    testNearestWaypoint();
    testTargetPoint();
    testSteeringSaturation();

    std::cout << "All Pure Pursuit tests passed.\n";
    return 0;
}
