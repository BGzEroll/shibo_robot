#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>

namespace control
{
    enum class balance_mode : uint8_t
    {
        OFF,
        BALANCE,
        DIRECT,
        RECOVER
    };

    struct balance_command
    {
        balance_mode mode = balance_mode::OFF;

        float linear_vel = 0.0f;
        float yaw_rate = 0.0f;

        // 左右轮目标电压均以前进为正，单位 V。
        float direct_left_V = 0.0f;
        float direct_right_V = 0.0f;

        float recover_blend = 1.0f;
        float feedback_scale = 1.0f;

        bool yaw_feedback = false;
        bool linear_feedback = true;

        bool reset_reference = false;
    };
}

namespace balance
{
    struct wheel_counts { int32_t left, right; };

    struct output
    {
        float left_V = 0.0f;
        float right_V = 0.0f;
        float requested_left_V = 0.0f;
        float requested_right_V = 0.0f;
    };

    struct config
    {
        // 左右轮各六项：俯仰角、角速度、线速度、偏航角速度、线速度误差积分、偏航角速度误差积分。
        // 每项四个系数按三次、二次、一次、常数排列。
        // wip_gain_export.m 的 1 ms 离散 LQI 增益，输出以前进为正。
        float gain_poly[2][6][4] =
        {
            {
                {3829.104004f, -1000.155396f, 210.1267548f, 28.21607971f},
                {-1182.341187f, 310.2153931f, -2.234579563f, 2.006257534f},
                {-17109.89844f, 3868.537842f, -304.0461121f, 29.02061844f},
                {0.0f, 0.0f, 0.0f, 1.115859151f},
                {1032.383911f, -198.019104f, 8.456412315f, -26.30652618f},
                {0.0f, 0.0f, 0.0f, -7.116026878f}
            },
            {
                {3829.104004f, -1000.155396f, 210.1267548f, 28.21607971f},
                {-1182.341187f, 310.2153931f, -2.234579563f, 2.006257534f},
                {-17109.89844f, 3868.537842f, -304.0461121f, 29.02061844f},
                {0.0f, 0.0f, 0.0f, -1.115859151f},
                {1032.383911f, -198.019104f, 8.456412315f, -26.30652618f},
                {0.0f, 0.0f, 0.0f, 7.116026878f}
            }
        };

        float wheel_radius_m = 0.0263f;
        float model_height_m = 0.048f;
        float height_min_m = 0.031f;
        float height_max_m = 0.082f;

        float pitch_offset_rad = 0.0f;

        // 电压反馈增益的整体比例。
        float voltage_scale = 1.0f;

        float reference_filter_s = 0.08f;

        float linear_integral_limit_m = 0.08f;
        float yaw_integral_limit_rad = 0.30f;
    };

    void init(const config &settings);
    void reset();
    output step(float height_m, float pitch_rad, float pitch_rate_rad_s,
        float linear_speed_m_s, float yaw_rate_rad_s, float dt_s,
        const control::balance_command &command = {}, float voltage_limit_V = 3.85f, wheel_counts counts = {});
}

#endif
