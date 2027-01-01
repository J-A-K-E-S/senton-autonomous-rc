#include <cmath>
#include "senton_control/pure_pursuit.hpp"
#include <optional>
#include <limits>
#include <stdexcept>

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

std::optional<Point> findLookaheadPoint(
    const Point& waypoint_a, const Point& waypoint_b,
    double lookahead_distance
){
    const double dx = waypoint_b.x - waypoint_a.x;
    const double dy = waypoint_b.y - waypoint_a.y;

    const double a = dx * dx + dy * dy;
    const double b = 2*(waypoint_a.x * dx + waypoint_a.y*dy);
    const double c = (waypoint_a.x * waypoint_a.x) + (waypoint_a.y * waypoint_a.y) - (lookahead_distance * lookahead_distance);
    const double discriminant = b * b - 4 * a * c;

    if (a == 0.0 || discriminant < 0.0) {
        return std::nullopt;
    }
    const double t1 = (-b + std::sqrt(discriminant)) /( 2 * a);
    const double t2 = (-b - std::sqrt(discriminant)) / (2 * a);
    if (t1 >=0.0 && t1 <= 1.0) {
        Point lookahead{};
        lookahead.x = waypoint_a.x + t1 * dx;
        lookahead.y = waypoint_a.y + t1 * dy;

        return lookahead;
    } else if(t2 >= 0.0 && t2 <= 1.0) {
        Point lookahead{};
        lookahead.x = waypoint_a.x + t2 * dx;
        lookahead.y = waypoint_a.y + t2 * dy;
        return lookahead;
    }
    return std::nullopt;
}
std::size_t findNearestWaypoint(
    const VehicleState& vehicle,
    const std::vector<Point>& path
)
{
    if (path.empty()) {
        throw std::invalid_argument("Reference path is empty");
    }

    std::size_t nearest_index = 0;

    double min_distance_squared =
        std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < path.size(); ++i) {

        const double dx = path[i].x - vehicle.x;
        const double dy = path[i].y - vehicle.y;
        const double distance_squared = (dx * dx) + (dy * dy);
        if (distance_squared < min_distance_squared){
            min_distance_squared = distance_squared;
            nearest_index = i;
        }
    }

    return nearest_index;
}
std::optional<Point> findTargetPoint(
    const VehicleState& vehicle,
    const std::vector<Point>& path,
    double lookahead_distance
)
{
    if (path.size() < 2 || lookahead_distance <=0.0){
        return std::nullopt;
    }
    const std::size_t nearest_index =
        findNearestWaypoint(vehicle, path);

    for(std::size_t i = 0; i < path.size(); ++i){
        const std::size_t index_a =
            (nearest_index + i ) % path.size();
        const std::size_t index_b =
            (index_a + 1) % path.size();
        const Point local_a =
            globalToLocal(vehicle,path[index_a]);
        const Point local_b =
            globalToLocal(vehicle,path[index_b]);
        const std::optional<Point> target =
            findLookaheadPoint(local_a, local_b, lookahead_distance);
        if (target.has_value() && target.value().x > 0.0){
            return target;
        }
    }
    return std::nullopt;
}
double limitSteeringAngle(
    double requested_angle,
    double max_steering_angle
)
{
    if (requested_angle > max_steering_angle)
        return max_steering_angle;
    else if( requested_angle < -max_steering_angle)
        return -max_steering_angle;
    else
        return requested_angle;
}
