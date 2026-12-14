#pragma once
#include "wheel.h"

namespace wheel
{
    constexpr uint32_t PWM_PEAK = 2000;
    constexpr int32_t Q15_ONE = 32768;
    constexpr int32_t OUTPUT_LIMIT = 18919;

    // 线性 SVPWM 的最大相电压峰值为母线电压 / √3，线电压峰值可达母线电压。
    constexpr int32_t linear_limit_mV(int32_t bus_mV)
    {
        return bus_mV * OUTPUT_LIMIT / Q15_ONE;
    }

    // 机械角一圈为 65536。44798 = round(2^32 * 65536 / (2π * 10^9))。
    // 预测窗口最多 1000 us，两个 32 位操作数相乘后，舍入并取高字。
    inline int32_t phase_advance(int32_t mrad_s, int32_t age_us)
    {
        return static_cast<int32_t>((int64_t(mrad_s) * (age_us * 44798) + (1LL << 31)) >> 32);
    }

    struct pwm_values { uint32_t phase[3]; };
    pwm_values modulate(int32_t uq, uint16_t phase);

    int32_t normalize_mV(int32_t requested_mV, int32_t bus_mV);
}
