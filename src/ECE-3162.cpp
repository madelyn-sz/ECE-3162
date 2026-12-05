#include <algorithm>
#include <hardware/gpio.h>
#include <pico/platform/common.h>
#include <pico/stdio_usb.h>
#include <pico/time.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/timer.h"
#include "hardware/watchdog.h"
#include "hardware/clocks.h"
#include "hardware/uart.h"
#include "hardware/pwm.h"
#include "imu.hpp"
#include "motor.hpp"
#include "pid.hpp"
#include "odometry.hpp"
#include "purepursuit.hpp"
#include "feedforward.hpp"
#include "path.h"

struct Datapoint {
    float command;
    float left;
    float right;
};


struct Log {
    Pose robot_pose;
    Point goal_point;
    
    Log(Pose robot_pose, Point goal_point) : robot_pose(robot_pose), goal_point(goal_point) {

    }
};

struct Positions {
    float left;
    float right;
};

constexpr i2c_inst_t* I2C_IMU_INST = i2c1;
constexpr uint8_t I2C_IMU_ADDRESS = 0x6A;

constexpr uint8_t I2C_IMU_SCL = 27;
constexpr uint8_t I2C_IMU_SDA = 26;

constexpr uint8_t GPIO_DRIVER_PHASE_A_PIN = 18;
constexpr uint8_t GPIO_DRIVER_ENABLE_A_PIN = 19;

constexpr uint8_t GPIO_DRIVER_PHASE_B_PIN = 20;
constexpr uint8_t GPIO_DRIVER_ENABLE_B_PIN = 21;

constexpr uint8_t GPIO_HALL_A_CH_A_PIN = 2; // CH_B after on GPIO 3
constexpr uint8_t GPIO_HALL_B_CH_A_PIN = 4; // CH_B after on GPIO 5

auto motor_right = Motor(GPIO_DRIVER_PHASE_A_PIN, GPIO_DRIVER_ENABLE_A_PIN, GPIO_HALL_A_CH_A_PIN, 0.06, false);
auto motor_left = Motor(GPIO_DRIVER_PHASE_B_PIN, GPIO_DRIVER_ENABLE_B_PIN, GPIO_HALL_B_CH_A_PIN, 0.06, true);

auto imu = Imu({
    .i2c_baud = 400*1000, // 400 kHz
    .update_freq = 104, // 104 Hz
    .i2c_inst = I2C_IMU_INST,
    .i2c_address = I2C_IMU_ADDRESS,
    .i2c_sda_pin = I2C_IMU_SDA,
    .i2c_scl_pin = I2C_IMU_SCL
});

//std::vector<Log> logs;

void follow_path(void)
{
    Odometry odometry = Odometry(&motor_left, &motor_right, &imu);

    Feedforward ff_left = Feedforward(0.120602044682, 1.41619489674);
    Feedforward ff_right = Feedforward(0.121073160144, 1.41338118638);

    // may need to be tuned, likely similar to old
    Pid pid_left = Pid(2, 0, 0);
    Pid pid_right = Pid(2, 0, 0);

    PurePursuit pursuit_controller = PurePursuit(0.2, 0.155, 0.5, 0.1, path);

    motor_left.tare();
    motor_right.tare();
    imu.calibrate();
    odometry.start();
    
    absolute_time_t start_time = get_absolute_time();
    absolute_time_t last_time = start_time;

    //logs.reserve(2048);

    while (true) {
        float left_position = motor_left.get_position();
        float right_position = motor_right.get_position();
        float angular_rotation = imu.get_rotation(true);

        float current_forward = (left_position + right_position) / 2.0;
        float current_theta = angular_rotation;
        
        motor_left.encoder_update();
        motor_right.encoder_update();
        imu.imu_update();
        odometry.odometry_update(current_forward, current_theta);

        Pose robot_pose = odometry.get_pose();
        Point goal_point = pursuit_controller.search_for_goal(robot_pose);

        float distance_to_goal = std::sqrt(std::pow(goal_point.x - robot_pose.x, 2) + std::pow(goal_point.y - robot_pose.y, 2));
        absolute_time_t current_time = get_absolute_time();

        float elapsed_ms = absolute_time_diff_us(start_time, current_time) / 1000.0f;
        float delta_ms = absolute_time_diff_us(last_time, current_time) / 1000.0f;
        

        printf("%f\r\n", elapsed_ms);
        if ((distance_to_goal < 0.05 && pursuit_controller.within_n_points(20)) || elapsed_ms > 20000) {
            break;
        }

        pursuit_controller.step(goal_point);
        Command command = pursuit_controller.calculate_drivetrain_command(robot_pose, goal_point);

        float left_velocity = motor_left.get_velocity();
        float right_velocity = motor_right.get_velocity();

        float cmd_left = std::clamp<float>(ff_left.calculate(command.left_velocity) + pid_left.calculate(left_velocity, command.left_velocity), -1.0, 1.0);
        float cmd_right = std::clamp<float>(ff_right.calculate(command.right_velocity) + pid_right.calculate(right_velocity, command.right_velocity), -1.0, 1.0);

        motor_left.set_pwm(cmd_left);
        motor_right.set_pwm(cmd_right);


        if (delta_ms > 20) {
            /*if (logs.size() < 2048) {
                logs.push_back(Log(robot_pose, goal_point));
            }*/
            last_time = current_time;
        }
        
        sleep_ms(5);
    }

    motor_left.set_pwm(0);
    motor_right.set_pwm(0);

    while (true) {
        if (stdio_usb_connected()) {
            break;
        }
        sleep_ms(500);
    }

    /*
    printf("Target:\r\n");
    for(auto log : logs) {
        printf("%f, %f\r\n", log.goal_point.x, log.goal_point.y);
    }

    printf("Measured:\r\n");
    for(auto log : logs) {
        printf("%f, %f, %f\r\n", log.robot_pose.x, log.robot_pose.y, log.robot_pose.theta * (180.0/M_PI));
    }
    */
}

float buf_accel_x[100];
float buf_accel_z[100];

void estimate_pitch() {
    for(int i = 0; i < 100; i++) {
        imu.imu_update();
        buf_accel_x[i] = imu.get_accel_x();
        buf_accel_z[i] = imu.get_accel_z();
        sleep_ms(20);
    }

    float avg_accel_x = 0;
    float avg_accel_z = 0;

    for(int i = 0; i< 100; i++) {
        avg_accel_x+=buf_accel_x[i];
        avg_accel_z+=buf_accel_z[i];
    }

    avg_accel_x = avg_accel_x / 100 / 1000;
    avg_accel_z = avg_accel_z / 100 / 1000;

    printf("Pitch estimate: %f\n", std::atan2(-avg_accel_x, avg_accel_z) * 180.0f / M_PI);
}

Datapoint drivetrain_data[10];

void characterize_drivetrain() {
    for(int i = 1; i < 11; i++) {
        float pwm = i/10.0f;

        motor_left.set_pwm(pwm);
        motor_right.set_pwm(pwm);

        for(int j = 0; j < 50; j++) {
            sleep_ms(10);
        }
        
        float left_velocity = 0;
        float right_velocity = 0;

        for(int j = 0; j < 150; j++) {
            motor_left.encoder_update();
            motor_right.encoder_update();
            left_velocity += motor_left.get_velocity() / 150.0f;
            right_velocity += motor_right.get_velocity() / 150.0f;
            sleep_ms(10);
        }

        motor_left.set_pwm(0);
        motor_right.set_pwm(0);

        drivetrain_data[i - 1] = Datapoint{
            .command = pwm,
            .left = left_velocity,
            .right = right_velocity
        };


        sleep_ms(5000);
    }

    while (!stdio_usb_connected()) {
        sleep_ms(100);
    }

    for(auto point : drivetrain_data) {
        printf("%f,%f,%f\n", point.command, point.left, point.right);
    }
}

int main()
{
    stdio_init_all();

    // set indicator LED
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, true);

    printf("System Clock Frequency is %d Hz\n", clock_get_hz(clk_sys));
    printf("USB Clock Frequency is %d Hz\n", clock_get_hz(clk_usb));

    motor_left.initialize();
    motor_right.initialize();
    
    // phase calibration from test runs
    motor_left.set_calibration(70, 125, 198);
    motor_right.set_calibration(51, 96, 205);
    
    imu.initialize();
    imu.calibrate();

    motor_left.tare();
    motor_right.tare();

    follow_path();

    return 0;
}
