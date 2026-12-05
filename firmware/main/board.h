#pragma once

#include "driver/gpio.h"

namespace board
{
#ifdef SHIBO_DRIVE_SERVOS
    constexpr bool drive_servos = true;
#else
    constexpr bool drive_servos = false;
#endif

    // FOC A/B/C on M0 are IN3/IN2/IN1. M1 uses IN1/IN2/IN3.
    constexpr gpio_num_t left_pwm[] = {GPIO_NUM_32, GPIO_NUM_33, GPIO_NUM_25};
    constexpr gpio_num_t right_pwm[] = {GPIO_NUM_26, GPIO_NUM_27, GPIO_NUM_14};
    constexpr gpio_num_t left_enable = GPIO_NUM_22;
    constexpr gpio_num_t right_enable = GPIO_NUM_12;
    constexpr gpio_num_t left_sda = GPIO_NUM_19, left_scl = GPIO_NUM_18;
    constexpr gpio_num_t right_sda = GPIO_NUM_23, right_scl = GPIO_NUM_5;
    constexpr gpio_num_t leg_tx = GPIO_NUM_17, leg_rx = GPIO_NUM_16;
    constexpr int left_leg_id = 1, right_leg_id = 2;
    constexpr float bus_voltage_ratio = 3.97f;
}
