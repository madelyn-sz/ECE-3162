#pragma once
#include "pico/time.h"
#include "motor.hpp"
#include "imu.hpp"

struct Pose {
    float x = 0;
    float y = 0;
    float theta = 0;
};

class Odometry {
    Pose pose;

    float previous_forward = 0;
    float previous_theta = 0;

    repeating_timer_t update_timer;
public:
    Motor* left;
    Motor* right;
    Imu* imu;
    
    Odometry(Motor* left, Motor* right, Imu* imu);

    void start();
    void odometry_update(float current_forward, float current_theta);
    Pose get_pose();
    void set_pose(Pose new_pose);
};