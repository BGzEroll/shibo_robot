#include "controller/wheel_speed.h"
#include <cassert>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace wheel;
    speed_loop left(side::left), right(side::right);
    // 查表以 AS5600 的上电原始位置为基准，反转跨零和多圈后应连续。
    for(int count = -4096; count < 4096; ++count)
    {
        const auto a = left.step({}, 0, count, 1000, 3850);
        const auto b = left.step({}, 0, count + 4096, 1000, 3850);
        const auto c = left.step({}, 0, count + 1, 1000, 3850);
        assert(a.applied_mV == b.applied_mV);
        assert(std::abs(a.applied_mV - c.applied_mV) <= 11);
    }
    const int32_t idle = left.step({}, 0, 0, 1000, 3850).applied_mV;
    assert(right.step({}, 0, 0, 1000, 3850).applied_mV != idle);
    // 持续饱和后松开，不应残留积分。
    for(int i = 0; i < 1000; ++i)
    {
        const auto forward = left.step({15000}, -15000, 0, 1000, 3850);
        assert(forward.requested_mV > 3850 && forward.applied_mV == 3850);
        const auto reverse = right.step({-15000}, 15000, 0, 1000, 2700);
        assert(reverse.requested_mV < -2700 && reverse.applied_mV == -2700);
    }
    assert(left.step({}, 0, 0, 1000, 3850).applied_mV == idle);
    // 积分使用实际时间，两个轮子的状态互不影响。
    for(int i = 0; i < 100; ++i)
    {
        left.step({1000}, 0, 0, i % 2 ? 1100 : 900, 3850);
    }
    assert(std::abs(left.step({}, 0, 0, 1000, 3850).applied_mV - idle - 763) <= 1);
    left.reset();
    assert(left.step({}, 0, 0, 1000, 3850).applied_mV == idle);
    const auto accel = left.step({0, 60}, 0, 0, 1000, 3850);
    assert(accel.applied_mV == idle + 105);
    puts("speed tests passed: angle interpolation, saturation, time integration, reset, acceleration");
}
