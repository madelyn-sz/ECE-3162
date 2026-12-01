#pragma once
#include <vector>
#include <optional>
#include "odometry.hpp"

struct Point {
    float x;
    float y;
    float s;
    float k;

    Point(float x, float y, float s, float k);
};

struct Command {
    float left_velocity;
    float right_velocity;

    Command(float left_velocity, float right_velocity);
};

class PurePursuit {
    float lookahead_radius;
    float track_width;
    
    float max_velocity;
    float velocity_scaling;

    float adjusted_linear_velocity = max_velocity;
    float adjusted_lookahead_radius = lookahead_radius;

    int last_found_index = 0;
    std::vector<Point> path_points;

    bool is_valid_t(float t);
    std::optional<Point> calculate_path_intersection(Pose robot_position, Point segment_start, Point segment_end);

public:
    PurePursuit(float lookahead_radius, float track_width, float max_velocity, float velocity_scaling, std::vector<Point> path_points);
    Point search_for_goal(Pose robot_position);
    void step(Point goal_point);
    Command calculate_drivetrain_command(Pose robot_pose, Point goal_position);
    bool within_n_points(int n);
};