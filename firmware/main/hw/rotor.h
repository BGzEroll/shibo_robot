#pragma once
#include <algorithm>
#include <cstdint>
#include "wheel_math.h"

namespace sensor
{
    // timestamp_us 始终指向真实事务完成时刻。phase 为机械角，一圈 65536。
    struct encoder_data
    {
        uint64_t timestamp_us = 0;
        int32_t full_count = 0;
        int32_t speed_mrad_s = 0;
        int32_t accel_rad_s2 = 0;
        uint32_t interval_us = 0;
        int32_t phase_correction = 0;
    };

    struct rotor_state
    {
        uint16_t phase;
        int32_t speed_mrad_s;
        uint32_t age_us;
        bool valid;
    };

    __attribute__((always_inline)) inline rotor_state predict(const encoder_data &x, uint64_t at)
    {
        const uint64_t age = at > x.timestamp_us ? at - x.timestamp_us : 0;
        const int32_t dt = std::min<uint64_t>(age, 1000);
        const int32_t dv = x.accel_rad_s2 * dt / 1000;
        const uint16_t phase = (uint32_t(x.full_count) << 4) + x.phase_correction +
            wheel::phase_advance(x.speed_mrad_s + dv / 2, dt);
        return {phase, x.speed_mrad_s + dv, uint32_t(std::min<uint64_t>(age, UINT32_MAX)),
            x.timestamp_us != 0 && at >= x.timestamp_us && age <= 5000};
    }
}
