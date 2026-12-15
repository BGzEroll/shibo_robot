#pragma once

// tools/ground_candidate.py 生成。两行分别为共模与差模的非零列。
namespace wheel
{
    constexpr unsigned pi_khz = 5;
    constexpr int left_kp = 46, right_kp = 49;
    constexpr float pitch_gain = 1.7699920f, rate_gain = 0.2059826f;
    constexpr float speed_gain = 2.5291316f, position_gain = 1.2742587f, integral_gain = -0.0444129f;
    constexpr float yaw_integral_ref = 0.2780940f;
    constexpr float yaw_gain = -0.0348876f, heading_gain = -0.1579609f, diff_gain = -0.0231326f;
}
