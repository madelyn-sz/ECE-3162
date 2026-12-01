#include "odometry.hpp"

#include <cmath>

Odometry::Odometry(Motor* left, Motor* right, Imu* imu) : left(left), right(right), imu(imu) {

}

static bool odometry_update_callback(repeating_timer_t *t) {
    Odometry* self = static_cast<Odometry*>(t->user_data);

    float angular_rotation = self->imu->get_rotation(true);
    float left_position = self->left->get_position();
    float right_position = self->right->get_position();
    
    float current_forward = (left_position + right_position) / 2.0;
    float current_theta = angular_rotation;

    self->odometry_update(current_forward, current_theta);
    return true;
}

void Odometry::start() {
    //add_repeating_timer_ms(-20, odometry_update_callback, this, &update_timer);
}

void Odometry::odometry_update(float current_forward, float current_theta) {
    float delta_forward = current_forward - previous_forward;
    float delta_theta = current_theta - previous_theta;

    // local frame deltas
    float local_x = delta_forward;
    float local_y = 0; // our robot should not slide laterally, remnant from code for robot with horizontal dead wheel

    // If we did not travel in a straight line, approximate our motion as a circular arc
    // constant v, constant omega
    if (std::abs(delta_theta) > 1e-3) {
        double R = local_x / delta_theta; // turn radius

        // use parameterization of circle centered at (0, R) to update local x and y
        local_x = R * std::sin(delta_theta); // forward chord
        local_y = R * (1.0 - std::cos(delta_theta)); // lateral chord
    }

    // use the average heading as the amount by which to rotate back into the world frame
    double average_theta = (previous_theta + current_theta) / 2;

    // rotate local deltas into the world frame and integrate
    pose.x = pose.x + (local_x * std::cos(average_theta) - local_y * std::sin(average_theta));
    pose.y = pose.y + (local_y * std::cos(average_theta) + local_x * std::sin(average_theta));
    pose.theta = current_theta;

    previous_forward = current_forward;
    previous_theta = current_theta;
}

Pose Odometry::get_pose() {
    return pose;
}

void Odometry::set_pose(Pose new_pose) {
    pose = new_pose;
}