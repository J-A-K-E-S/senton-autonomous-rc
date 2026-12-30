#include "senton_control/pure_pursuit.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>
#include <optional>

namespace {

constexpr double tolerance = 1e-9;
constexpr double wheelbase = 0.327;  // metres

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
    constexpr double notebook_tolerance = 1e-5;
    const Point local_goal{0.758946, 0.252982};

    const auto curvature = calculateCurvature(local_goal);
    assert(curvature.has_value());
    assert(std::abs(curvature.value() - 0.79057) < notebook_tolerance);

    const double steering_angle = calculateSteeringAngle(curvature.value(), wheelbase);
    assert(std::abs(steering_angle - 0.25298) < notebook_tolerance);
}

}  // namespace

int main()
{
    testGlobalToLocal();
    testCurvature();
    testSteeringAngle();
    testSteeringFromLocalGoal();

    std::cout << "All Pure Pursuit tests passed.\n";
    return 0;
}
