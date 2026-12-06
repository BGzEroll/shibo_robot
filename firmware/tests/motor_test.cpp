#include "hw/wheel_math.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

int main()
{
    for(unsigned phase = 0; phase < 65536; phase += 17)
    {
        const auto idle = wheel::modulate(0, phase);
        for(auto cmp : idle.phase){assert(cmp == 1000);}
        const auto full = wheel::modulate(wheel::OUTPUT_LIMIT, phase);
        for(auto cmp : full.phase){assert(cmp > 0 && cmp < wheel::PWM_PEAK);}
    }
    // 同一个电压指令在不同 ADC 母线下保持伏特值，到调制边界才限幅。
    for(float bus_V : {6.0f, 7.4f, 8.4f})
    {
        for(int mV : {-8000, -3850, -1, 0, 1, 3850, 8000})
        {
            const float applied = wheel::normalize_mV(mV, 32.768f / bus_V) * bus_V / 32768;
            const float limit = wheel::OUTPUT_LIMIT * bus_V / 32768;
            assert(fabsf(applied - std::clamp(mV * 0.001f, -limit, limit)) < 0.0002f);
        }
    }
    puts("motor tests passed: bus normalization, signed voltage, PWM clipping");
}
