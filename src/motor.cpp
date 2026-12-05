#include "motor.hpp"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "quadrature_encoder_substep.h"
#include <cstdint>
#include <cmath>
#include <algorithm>

// encoder PIO program for quadrature substep counting
static bool PIO_INITIALIZED = false;
PIO Motor::pio;
uint32_t Motor::sm;
uint Motor::program_offset;

void Motor::initialize_pio() {
    Motor::pio = pio0;
    Motor::sm = 0;
    Motor::program_offset = pio_add_program(Motor::pio, &quadrature_encoder_substep_program);
}


void Motor::initialize() {
    if (!PIO_INITIALIZED) {
        Motor::initialize_pio();
        PIO_INITIALIZED = true;
    }

    assert(Motor::sm < 4);

    substep_init_state(Motor::pio, Motor::sm, encoder_pin, &state);
    state.idle_stop_samples = 20;

    Motor::sm++;

    gpio_init(phase_pin);
    gpio_set_dir(phase_pin, GPIO_OUT);
    gpio_put(phase_pin, true);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, 1.0f);
    pwm_config_set_wrap(&cfg, PWM_WRAP);

    pwm_init(pwm_gpio_to_slice_num(enable_pin), &cfg, true);
    gpio_set_function(enable_pin, GPIO_FUNC_PWM);

    tare();
}

void Motor::set_pwm(float value) {
    value = std::clamp(value, -1.0f, 1.0f);

    bool forward = value >= 0.0f;

    uint16_t level = static_cast<uint16_t>(
        std::abs(value) * (PWM_WRAP + 1)
    );

    gpio_put(phase_pin, !forward ^ reverse);
    pwm_set_gpio_level(enable_pin, level);
}

Motor::Motor(
    uint8_t phase_pin, 
    uint8_t enable_pin, 
    uint8_t encoder_pin,
    float wheel_diameter,
    bool reverse
) : phase_pin(phase_pin), enable_pin(enable_pin), encoder_pin(encoder_pin), wheel_diameter(wheel_diameter), reverse(reverse) {

}

void Motor::encoder_update() {
    substep_update(&state);
}

void Motor::tare() {
    start = state.position;
}

float Motor::get_position() const {
    int direction = reverse ? -1 : 1;
    return direction * static_cast<float>(state.position - start) / SUBSTEPS_PER_STEP / ENCODER_RESOLUTION * wheel_diameter * M_PI;
}

float Motor::get_velocity() const {
    int direction = reverse ? -1 : 1;
    return direction * static_cast<float>(state.speed) / SUBSTEPS_PER_STEP / ENCODER_RESOLUTION * wheel_diameter * M_PI;
}

int Motor::get_raw_counts() const {
    return state.position - start;
}

void Motor::set_calibration(int step0, int step1, int step2) {
    substep_set_calibration_data(&state, step0, step1, step2);
}