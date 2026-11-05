
#include <cassert>
#include <cmath>
#include <iostream>
#include "senton_control/bicycle_model.hpp"

// Prevent compiling a test executable with assertions disabled.
#ifdef NDEBUG
#error "Assertions must be enabled for bicycle model tests"
#endif

constexpr double tolerance = 1e-9;
constexpr double wheelbase = 0.327;

void assert_near(double actual, double expected) {
    assert(std::isfinite(actual));
    assert(std::abs(actual - expected) < tolerance);
}

void test_straight_line() {
    VehicleState initial_state{1.0, 2.0, 0.0};

    VehicleState result = euler_step(initial_state, 2.0, 0.0, 0.1);

    assert_near(result.x, 1.2);
    assert_near(result.y, 2.0);
    assert_near(result.theta, 0.0);
}

void test_left_turn() {
    VehicleState initial_state{0.0, 0.0, 0.0};

    // A 1-metre turning radius at 2 m/s gives
    // a heading change of 0.2 radians in 0.1 seconds.
    double steering_angle = std::atan(wheelbase);

    VehicleState result =
        euler_step(initial_state, 2.0, steering_angle, 0.1);

    assert_near(result.x, 0.2);
    assert_near(result.y, 0.0);
    assert_near(result.theta, 0.2);
}

void test_right_turn() {
    VehicleState initial_state{0.0, 0.0, 0.0};

    // Same turning radius, opposite direction.
    double steering_angle = -std::atan(wheelbase);

    VehicleState result =
        euler_step(initial_state, 2.0, steering_angle, 0.1);

    assert_near(result.x, 0.2);
    assert_near(result.y, 0.0);
    assert_near(result.theta, -0.2);
}

void test_zero_velocity() {
    VehicleState initial_state{1.0, 2.0, 0.5};

    VehicleState result =
        euler_step(initial_state, 0.0, 0.2, 0.1);

    assert_near(result.x, initial_state.x);
    assert_near(result.y, initial_state.y);
    assert_near(result.theta, initial_state.theta);
}

void test_initial_heading() {
    constexpr double pi = 3.14159265358979323846;

    VehicleState initial_state{1.0, 2.0, pi / 2.0};

    VehicleState result =
        euler_step(initial_state, 2.0, 0.0, 0.1);

    assert_near(result.x, 1.0);
    assert_near(result.y, 2.2);
    assert_near(result.theta, pi / 2.0);
}
void test_circular_trajectory() {
    constexpr double wheelbase = 0.327;
    constexpr double velocity = 2.0;
    constexpr double dt = 0.01;
    constexpr int steps = 100;

    const double steering_angle = std::atan(wheelbase);
    VehicleState state{0.0, 0.0, 0.0};

    for (int i = 0; i < steps; ++i) {
        state = euler_step(state, velocity, steering_angle, dt);
    }

    // Exact circular trajectory after 1 second.
    const double expected_x = std::sin(2.0);
    const double expected_y = 1.0 - std::cos(2.0);
    const double expected_theta = 2.0;

    // Euler integration has numerical position error.
    assert(std::abs(state.x - expected_x) < 0.02);
    assert(std::abs(state.y - expected_y) < 0.02);
    assert(std::abs(state.theta - expected_theta) < 1e-9);
}
int main() {
    test_straight_line();
    std::cout << "[PASS] Straight-line motion\n";

    test_left_turn();
    std::cout << "[PASS] Left turn\n";

    test_right_turn();
    std::cout << "[PASS] Right turn\n";

    test_zero_velocity();
    std::cout << "[PASS] Zero velocity\n";

    test_initial_heading();
    std::cout << "[PASS] Initial heading\n";

    test_circular_trajectory();
    std::cout << "[PASS] Circular trajectory validation\n";

    std::cout << "\nAll 6 bicycle model tests passed!\n";

    return 0;
}
