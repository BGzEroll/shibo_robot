#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>
#include "wheel_speed.h"

namespace control
{
    enum class balance_mode : uint8_t
    {
        OFF,
        BALANCE,
        DIRECT,
        PARK,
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

        float park_start_pitch = 0.0f;
        float recover_blend = 1.0f;
        float feedback_scale = 1.0f;

        bool yaw_feedback = false;
        bool linear_feedback = true;

        bool reset_reference = false;
    };
}

namespace balance
{
    struct wheel_feedback
    {
        int32_t left, right;
        int32_t left_mrad_s = 0, right_mrad_s = 0;
        wheel::drive_output voltage{};
    };

    struct motion_state
    {
        float body_speed, equilibrium, position_error, reference, integral_V;
        bool braking;
    };

    struct output
    {
        float left_V = 0.0f;
        float right_V = 0.0f;
        float requested_left_V = 0.0f;
        float requested_right_V = 0.0f;
        bool velocity = false;
        int32_t left_ref = 0, right_ref = 0;
        motion_state motion{};
    };

    struct config
    {
        // 左右轮各六项：俯仰角、角速度、线速度、偏航角速度、线速度误差积分、偏航角速度误差积分。
        // 每项四个系数按三次、二次、一次、常数排列。
        // wip_gain_export.m 的 1 ms 离散 LQI 增益，输出以前进为正。
        float gain_poly[2][6][4] =
        {
            {
                {2706.201904f, -707.1209106f, 175.0044403f, 27.72397423f},
                {-1118.255981f, 295.026062f, -2.153603792f, 1.901606202f},
                {-17098.53516f, 3862.745361f, -303.4234924f, 28.76643181f},
                {0.0f, 0.0f, 0.0f, 1.196860909f},
                {1222.12085f, -231.4574585f, 9.476636887f, -26.1484127f},
                {0.0f, 0.0f, 0.0f, -7.155692101f}
            },
            {
                {2706.201904f, -707.1209106f, 175.0044403f, 27.72397423f},
                {-1118.255981f, 295.026062f, -2.153603792f, 1.901606202f},
                {-17098.53516f, 3862.745361f, -303.4234924f, 28.76643181f},
                {0.0f, 0.0f, 0.0f, -1.196860909f},
                {1222.12085f, -231.4574585f, 9.476636887f, -26.1484127f},
                {0.0f, 0.0f, 0.0f, 7.155692101f}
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
        const control::balance_command &command, float voltage_limit_V, wheel_feedback counts = {});
}

#endif
