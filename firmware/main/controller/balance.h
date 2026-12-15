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
        PARK,
        RECOVER
    };

    struct balance_command
    {
        balance_mode mode = balance_mode::OFF;

        float linear_vel = 0.0f;
        float yaw_rate = 0.0f;

        float park_start_pitch = 0.0f;
        float recover_blend = 1.0f;
        float feedback_scale = 1.0f;

        bool linear_feedback = true;

        bool reset_reference = false;
    };
}

namespace balance
{
    struct wheel_feedback
    {
        int32_t left, right;
        float integral_V = 0;
        bool saturated = false;
        float diff_integral_V = 0;
        bool diff_saturated = false;
    };

    struct motion_state
    {
        float body_speed, equilibrium, position_error, reference, integral_V;
        bool braking;
    };

    struct output
    {
        int32_t left_ref = 0, right_ref = 0;
        motion_state motion{};
    };

    struct config
    {
        float wheel_radius_m = 0.0263f;
        float pitch_offset_rad = 0.0f;

        float linear_integral_limit_m = 0.08f;
        float yaw_integral_limit_rad = 0.30f;
    };

    void init(const config &settings);
    void reset();
    output step(float pitch_rad, float pitch_rate_rad_s,
        float linear_speed_m_s, float yaw_rate_rad_s, float dt_s,
        const control::balance_command &command, wheel_feedback counts);
}

#endif
