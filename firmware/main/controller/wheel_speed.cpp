#include "wheel_speed.h"
#include "esp_attr.h"
#include <algorithm>

namespace wheel
{
    #include "wheel_ripple.inc"

    speed_output IRAM_ATTR speed_loop::step(speed_target target, int32_t measured_mrad_s,
                                           int32_t count, uint32_t dt_us, int32_t limit_mV)
    {
        const auto &table = ripple_mV[static_cast<unsigned>(motor)];
        const unsigned i = (static_cast<unsigned>(count) >> 4) & 127;
        const int32_t ripple = table[i] * (16 - (count & 15)) + table[(i + 1) & 127] * (count & 15);

        // mV 的 Q7 累加。比例 0.234375 V/(rad/s)，速度前馈取实测斜率的一半，
        // 加速度前馈 1.75 mV/(rad/s²)，摩擦项在 ±1 rad/s 内连续过零。
        const int32_t error = target.mrad_s - measured_mrad_s;
        const int32_t friction = 20 * std::clamp<int32_t>(target.mrad_s, -1000, 1000);
        const int32_t feedforward = 4 * target.mrad_s + 224 * target.rad_s2 + friction + 8 * ripple;
        const int32_t request = (30 * error + feedforward + (integral_q17 >> 10) + 64) >> 7;
        const int32_t applied = std::clamp(request, -limit_mV, limit_mV);
        // 误差用 mrad/s、时间用 us，累加器的单位为 2^-17 mV，Ki = 7.63 V/rad。
        if(applied == request || (request > applied ? error < 0 : error > 0))
        {
            const int32_t bound = limit_mV << 17;
            integral_q17 = std::clamp(integral_q17 + error * static_cast<int32_t>(dt_us), -bound, bound);
        }
        return {request, applied};
    }
}
