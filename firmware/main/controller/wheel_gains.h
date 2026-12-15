#pragma once

// tools/ground_candidate.py 生成。比例分母 128，按两轮平均增益重算固定腿反馈。
namespace wheel
{
    constexpr unsigned pi_khz = 5;
    constexpr int left_kp = 46, right_kp = 49;
    constexpr float pitch_gain = 2.677052f, rate_gain = 0.329192f;
    constexpr float speed_gain = 3.587513f, position_gain = 2.065217f, integral_gain = -0.050472f;
}
