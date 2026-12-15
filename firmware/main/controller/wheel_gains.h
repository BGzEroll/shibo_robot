#pragma once

// tools/ground_candidate.py 生成。比例分母 128，按两轮平均增益重算固定腿反馈。
namespace wheel
{
    constexpr unsigned pi_khz = 5;
    constexpr int left_kp = 46, right_kp = 49;
    constexpr float pitch_gain = 2.331663f, rate_gain = 0.257186f;
    constexpr float speed_gain = 2.639255f, position_gain = 1.900000f, integral_gain = -0.049142f;
}
