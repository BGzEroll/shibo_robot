#pragma once

// tools/ground_candidate.py 生成。两行分别为共模与差模的非零列。
namespace wheel
{
    constexpr unsigned pi_khz = 5;
    constexpr int left_kp = 46, right_kp = 49;
    constexpr float pitch_gain = 1.7401542f, rate_gain = 0.2069447f;
    constexpr float speed_gain = 2.5289981f, position_gain = 1.1792967f, integral_gain = -0.0443833f;
    constexpr float yaw_gain = -0.0424039f, heading_gain = -0.2644308f, diff_gain = -0.0264053f;
}
