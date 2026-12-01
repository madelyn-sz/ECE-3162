#include <cmath>
#include "feedforward.hpp"

Feedforward::Feedforward(float ks, float kv, float ka) : ks(ks), kv(kv), ka(ka) {

}

float Feedforward::calculate(float velocity, float acceleration) {
    return std::copysign(ks, velocity) + kv * velocity + ka * acceleration;
}