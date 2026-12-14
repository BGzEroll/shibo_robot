#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include "input.h"
#include "balance.h"

namespace control
{
    enum class mode : uint8_t
    {
        BOOT,
        BALANCE,
        SIT,
        JUMP,
        STOP,
        MIDDLE_CALIBRATION
    };

    enum class arm_state : uint8_t
    {
        preparing,
        init_failed,
        wait_sensor,
        wait_pitch,
        arming,
        active,
        tripped_sensor,
        tripped_pitch,
        stopped,
        wait_input,
        low_battery
    };

    struct feedback
    {
        float pitch_rad = 0.0f;
        float pitch_rate = 0.0f;

        float speed_m_s = 0.0f;
        float body_speed_m_s = 0.0f; // 上一控制拍的车身速度估计
        int32_t left_count = 0, right_count = 0;

        float yaw_angle = 0.0f;
        float yaw_rate = 0.0f;

        float roll_angle = 0.0f;
        float avg_leg_height = 0.048f;
    };

    struct status
    {
        uint64_t timestamp_us = 0;
        input_source source = input_source::NONE;
        arm_state state = arm_state::preparing;
        control::mode mode = control::mode::STOP;
        uint8_t phase = 0;

        feedback measured;
        balance::motion_state motion{};
        float target_speed_m_s = 0.0f;
        float command_linear_m_s = 0.0f;
        float command_yaw_rad_s = 0.0f;

        float bus_V = 0.0f;
        float requested_left_V = 0.0f, requested_right_V = 0.0f;
        float left_voltage_V = 0.0f;
        float right_voltage_V = 0.0f;

        uint32_t max_period_us = 0;
        uint32_t upright_ms = 0;

        uint8_t stale_sensors = 0; // bit 0 = IMU, 1 = left encoder, 2 = right encoder
        bool enabled = false;
        bool can_arm = false;
        bool calibration_sent = false;
    };

    // 固定腿上电对齐会主动转轮，姿态不能越过离地保护范围。
    constexpr bool alignment_pose(float pitch, float roll)
    {
        return pitch >= -0.61f && pitch <= 0.61f && roll >= -0.30f && roll <= 0.30f;
    }

    bool init(bool hardware_ready = true);
    status get_status();
    bool begin_configuration();
    void end_configuration();
}

#endif
