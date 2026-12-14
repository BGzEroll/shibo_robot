#include "hw/wheel_math.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

int main()
{
    for(unsigned phase = 0; phase < 65536; ++phase)
    {
        const auto idle = wheel::modulate(0, phase);
        for(auto cmp : idle.phase){assert(cmp == 1000);}
        const double angle = phase * (2 * std::acos(-1.) / 65536);
        for(int uq : {-18000, -5000, 5000, 18000})
        {
            const auto pwm = wheel::modulate(uq, phase);
            // 零序偏置会在相间作差时消掉。三组线电压应与精确正弦相差不到两拍。
            for(int i = 0; i < 3; ++i)
            {
                const int j = (i + 1) % 3;
                const double ideal = (std::sin(angle - j * 2.094395102393) -
                                      std::sin(angle - i * 2.094395102393)) * uq * 2000 / 32768;
                assert(std::abs(int(pwm.phase[i]) - int(pwm.phase[j]) - ideal) < 2.0);
            }
        }
        const auto full = wheel::modulate(wheel::OUTPUT_LIMIT, phase);
        for(auto cmp : full.phase){assert(cmp > 0 && cmp < wheel::PWM_PEAK);}
    }
    // 电角度 0 时 B、C 两相压差最大。避开比较器两端各一拍。
    for(int bus : {7400, 8320, 12000})
    {
        const int peak = wheel::linear_limit_mV(bus);
        assert(peak > 3850 && std::abs(peak - bus / std::sqrt(3.0)) < 1.5);
        const auto pwm = wheel::modulate(wheel::normalize_mV(peak, bus), 0);
        assert(pwm.phase[1] == wheel::PWM_PEAK - 1 && pwm.phase[2] == 1);
    }
    for(int w : {-65000, -1000, 0, 1000, 65000})
    {
        for(int us = 0; us <= 1000; ++us)
        {
            const double ideal = w * us * 65536.0 / (2 * std::acos(-1.) * 1e9);
            assert(std::abs(wheel::phase_advance(w, us) - ideal) < 0.503);
        }
    }
    assert(wheel::normalize_mV(3000, 0) == 0);
    // 同一个电压指令在不同 ADC 母线下保持伏特值，到调制边界才限幅。
    for(float bus_V : {6.0f, 7.4f, 8.4f})
    {
        for(int mV : {-8000, -3850, -1, 0, 1, 3850, 8000})
        {
            const float applied = wheel::normalize_mV(mV, lroundf(bus_V * 1000)) * bus_V / 32768;
            const float limit = wheel::OUTPUT_LIMIT * bus_V / 32768;
            assert(fabsf(applied - std::clamp(mV * 0.001f, -limit, limit)) < 0.0002f);
        }
    }
    puts("motor tests passed: bus normalization, signed voltage, PWM clipping");
}
