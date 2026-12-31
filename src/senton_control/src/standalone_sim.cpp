#include <iostream>
#include "senton_control/bicycle_model.hpp"
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <stdexcept>
#include "senton_control/pure_pursuit.hpp"

std::vector<Point> loadReferencePath(
    const std::string& filename
)
{
    std::vector<Point> reference_path;
    std::ifstream file(filename);

    if (!file.is_open()) {
        throw std::runtime_error("failed to open reference path");

    }
    std::string line;
    std::getline(file,line);


    while(std::getline(file,line)){
        std::stringstream ss(line);
        Point waypoint{};
        char comma;

        if (!(ss >> waypoint.x >> comma >> waypoint.y)|| comma != ','){
            throw std::runtime_error("Invalid waypoint");
        }
        reference_path.push_back(waypoint);
    }
    return reference_path;
}

int main()
{
    const std::string filename =
        "data/trajectories/lap_3_path.csv";

    const std::vector<Point> path =
        loadReferencePath(filename);

    if (path.size() < 2) {
        std::cerr << "Invalid reference path\n";
        return 1;
    }

    std::cout << "Total waypoints: "
              << path.size() << '\n';

    constexpr double wheelbase = 0.327;
    constexpr double velocity = 2.0;
    constexpr double lookahead_distance = 0.8;
    constexpr double dt = 0.02;
    constexpr int steps = 750;

    VehicleState current_state{
        path.front().x,
        path.front().y,
        0.0
    };


    for (int i = 0; i < steps; ++i) {

    const auto local_target = findTargetPoint(
        current_state,
        path,
        lookahead_distance
    );

    if (!local_target.has_value()) {
        std::cerr << "Target lost at step " << i << '\n';
        break;
    }
    const std::optional<double> curvature = calculateCurvature(local_target.value());
    if (!curvature.has_value()){
        std::cerr << "Invalid curvature at step" << i <<'\n';
        break;
    }
    double steering_angle = calculateSteeringAngle(curvature.value(),wheelbase);
    current_state = euler_step(
    current_state,
    velocity,
    steering_angle,
    dt
);
    if ((i + 1) % 25 == 0) {
    std::cout << "Step: " << i + 1
              << " | X: " << current_state.x
              << " | Y: " << current_state.y
              << " | Heading: " << current_state.theta
              << " | Steering: " << steering_angle
              << '\n';
}

}
    return 0;
}