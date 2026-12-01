#pragma once
#include <limits>
#include <iostream>

class Pid {
public:
    float kp;
    float ki;
    float kd;

    float period;

    float p = 0;
    float i = 0;
    float d = 0;

    float last_measurement = std::numeric_limits<float>::quiet_NaN();
    float last_error = std::numeric_limits<float>::quiet_NaN();
    
    Pid(float kp=0, float ki=0, float kd=0, float period=0.02);

    float calculate(float measurement, float setpoint);
    void reset();
};