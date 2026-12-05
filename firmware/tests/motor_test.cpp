#include "hw/wheel_math.h"
#include "hw/battery.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    battery::state voltage;
    uint32_t reads = 0;
}

namespace battery
{
    /**
     * @brief 提供测试电压并记录读取次数
     *
     * @return 测试中的电池状态
     */
    state get()
    {
        reads++;
        return voltage;
    }
}

/**
 * @brief 验证实测电压更新周期、无效测量和定点电压换算
 *
 * @return 0 全部断言通过
 */
int32_t main()
{
    wheel::voltage_model model;
    wheel::config settings;
    for(unsigned phase = 0; phase < 65536; phase += 17)
    {
        const auto idle = wheel::modulate(0, phase);
        for(auto cmp : idle.phase){assert(cmp == 1000);}
        const auto full = wheel::modulate(wheel::OUTPUT_LIMIT, phase);
        for(auto cmp : full.phase){assert(cmp > 0 && cmp < wheel::PWM_PEAK);}
    }
    uint64_t now_us = 1000000;
    assert(!model.refresh(now_us, settings));
    voltage = {8.4f, true, false};
    assert(!model.refresh(now_us + 49999, settings));
    assert(reads == 1);

    const float samples[] = {8.4f, 7.4f, 6.0f};
    const int32_t torques[] = {-25000, 0, 25000};
    const int32_t speeds[] = {-12000, 0, 12000};
    for(float sample : samples)
    {
        now_us += 50000;
        voltage = {sample, true, sample < 7.4f};
        assert(model.refresh(now_us, settings));
        const uint32_t count = reads;
        assert(model.refresh(now_us + 49999, settings));
        assert(reads == count);
        assert(fabsf(model.alignment_uq * sample / 32768.0f - 3.0f) < 0.001f);

        for(int32_t torque : torques)
        {
            for(int32_t speed : speeds)
            {
                const int32_t uq = model.q_voltage(torque, speed);
                const double expected = settings.phase_resistance_ohm *
                    (torque * 1.0e-6) / settings.kt_Nm_A +
                    settings.ke_V_s_rad * (speed * 0.001);
                const double limit = wheel::OUTPUT_LIMIT * sample / 32768.0;
                assert(fabs(uq * sample / 32768.0 - std::clamp(expected, -limit, limit)) < 0.002);
            }
        }
    }

    voltage.valid = false;
    now_us += 50000;
    assert(!model.refresh(now_us, settings));
    voltage = {0.0f, true, true};
    now_us += 50000;
    assert(!model.refresh(now_us, settings));
    voltage = {7.8f, true, false};
    now_us += 50000;
    assert(model.refresh(now_us, settings));
    puts("motor tests passed: measured bus voltage, 50 ms updates, invalid measurement, alignment, torque, BEMF");
}
