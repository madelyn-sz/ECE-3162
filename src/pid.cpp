#include "pid.hpp"
#include <cmath>

Pid::Pid(float kp, float ki, float kd, float period) : kp(kp), ki(ki), kd(kd), period(period) {

}

float Pid::calculate(float measurement, float setpoint) {
    float error = setpoint - measurement;

    if (std::isnan(last_measurement)) {
        last_measurement = measurement;
    }

    p = kp * error;
    i = i + ki * error * period;
    d = kd * (last_measurement - measurement) / period;

    last_error = error;
    last_measurement = measurement;

    return p + i + d;
}

void Pid::reset() {
    p = 0;
    i = 0;
    d = 0;
}