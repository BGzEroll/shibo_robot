#pragma once

// tools/ground_candidate.py 生成。两行分别为共模与差模的非零列。
namespace wheel
{
    constexpr unsigned pi_khz = 5;
    constexpr int left_kp = 46, right_kp = 49;
    constexpr float pitch_gain = 1.7350483f, rate_gain = 0.2031750f;
    constexpr float speed_gain = 2.4900852f, position_gain = 1.0922159f, integral_gain = -0.0443146f;
    constexpr float yaw_gain = -0.0348876f, heading_gain = -0.1579609f, diff_gain = -0.0231326f;
}
