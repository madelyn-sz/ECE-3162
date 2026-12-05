#include "purepursuit.hpp"
#include <cmath>
#include <cstdio>
#include <algorithm>

Command::Command(float left_velocity, float right_velocity) : left_velocity(left_velocity), right_velocity(right_velocity) {

}

PurePursuit::PurePursuit(
    float lookahead_radius, 
    float track_width, 
    float max_velocity, 
    float velocity_scaling,
    std::span<const Point> path_points
) : lookahead_radius(lookahead_radius),
    track_width(track_width),
    max_velocity(max_velocity),
    velocity_scaling(velocity_scaling),
    path_points(path_points) {

}

bool PurePursuit::is_valid_t(float t) {
    constexpr float eps = 1e-6;
    return t >= -eps && t <= 1 + eps;
}

void PurePursuit::step(Point goal_point) {
    //adjusted_linear_velocity = std::clamp(max_velocity / (1.0f + velocity_scaling * std::abs(goal_point.k)), 0.25f, max_velocity);
    //adjusted_lookahead_radius = adjusted_linear_velocity * lookahead_radius / max_velocity;
}

std::optional<Point> PurePursuit::calculate_path_intersection(Pose robot_position, Point segment_start, Point segment_end) {
    float x = robot_position.x;
    float y = robot_position.y;

    float x_0 = segment_start.x;
    float y_0 = segment_start.y;

    float x_1 = segment_end.x;
    float y_1 = segment_end.y;

    float dx = x_1 - x_0;
    float dy = y_1 - y_0;

    // Solve the system for an intersection between a circle (our lookahead radius) and a line (our segment)
    double a = std::pow(dx, 2) + std::pow(dy, 2);
    double b = 2 *(dx * (x_0 - x) + dy * (y_0 - y));
    double c = std::pow(x_0 - x, 2) + std::pow(y_0 - y, 2) - std::pow(adjusted_lookahead_radius, 2);

    double discriminant = std::pow(b, 2) - 4 * a * c;

    if (a < 1e-12 || discriminant < 0) return std::nullopt;

    // Secant intersection
    double t_0 = (-b + std::sqrt(discriminant)) / (2 * a);
    double t_1 = (-b - std::sqrt(discriminant)) / (2 * a);
    
    // t values outside of [0, 1] lie along the infinite line 
    // defined by the two points, but not actually between them
    bool valid_0 = is_valid_t(t_0);
    bool valid_1 = is_valid_t(t_1);

    std::optional<Point> p_intersect_0 = Point(x_0 + t_0*dx, y_0 + t_0*dy);
    std::optional<Point> p_intersect_1 = Point(x_0 + t_1*dx, y_0 + t_1*dy);

    if (is_valid_t(t_0)) return Point(x_0 + t_0*dx, y_0 + t_0*dy);
    if (is_valid_t(t_1)) return Point(x_0 + t_1*dx, y_0 + t_1*dy);
    return std::nullopt;
}

Point PurePursuit::search_for_goal(Pose robot_position) {
    Point goal_position = path_points[last_found_index];
    
    for(int i = last_found_index; i < path_points.size()-1; i++) {
        Point p_0 = path_points[i];
        Point p_1 = path_points[i+1];
        
        std::optional<Point> p_intersect_wrapped = calculate_path_intersection(robot_position, p_0, p_1);

        if (p_intersect_wrapped) {
            Point p_intersect = *p_intersect_wrapped;

            // make sure the distance between the new goal point and the next path point
            // is less than the distance between the current position and the next path point
            double d_intersect = std::sqrt(
                std::pow(p_intersect.x - p_1.x, 2) + 
                std::pow(p_intersect.y - p_1.y, 2)
            );

            double d_robot = std::sqrt(
                std::pow(robot_position.x - p_1.x, 2) + 
                std::pow(robot_position.y - p_1.y, 2)
            );

            if (p_intersect_wrapped) {
                Point p_intersect = *p_intersect_wrapped;
                
                double d_intersect = std::hypot(p_intersect.x - p_1.x, p_intersect.y - p_1.y);
                double d_robot = std::hypot(robot_position.x - p_1.x, robot_position.y - p_1.y);

                bool is_forward = (static_cast<int>(i) > last_found_index) || (d_intersect < d_robot);

                if (is_forward) {
                    last_found_index = static_cast<int>(i);
                    goal_position = p_intersect;
                    break;
                }
            }
        }
    }

    return goal_position;
}

Command PurePursuit::calculate_drivetrain_command(Pose robot_pose, Point goal_position) {
    // calculate our cross track distance by transforming the goal point into the robot frame
    double theta = robot_pose.theta;
    double delta_x = goal_position.x - robot_pose.x;
    double delta_y = goal_position.y - robot_pose.y;

    double d_cross = -delta_x * std::sin(theta) + delta_y * std::cos(theta);

    // calculate our angular velocity command
    double omega = 2 * adjusted_linear_velocity * d_cross / std::pow(adjusted_lookahead_radius, 2);

    // convert our commands to left and right speeds
    double left_velocity = adjusted_linear_velocity - (omega * track_width) / 2;
    double right_velocity = adjusted_linear_velocity + (omega * track_width) / 2;


    return Command(left_velocity, right_velocity);
}

bool PurePursuit::within_n_points(int n) {
    return (path_points.size() - last_found_index) <= n;
}