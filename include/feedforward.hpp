#pragma once

class Feedforward {
public:
    float ks;
    float kv;
    float ka;

    Feedforward(float ks, float kv, float ka=0);
    float calculate(float velocity, float acceleration=0);
};