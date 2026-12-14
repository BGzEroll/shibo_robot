#ifndef WHEEL_H
#define WHEEL_H

#include <stdint.h>

namespace wheel
{
    struct config
    {
        int8_t left_wheel_direction = -1;
        int8_t right_wheel_direction = -1;
        float voltage_limit_V = 8.0f;  // 用户上限，实际输出还受当帧母线调制范围限制
    };

    struct timing
    {
        int32_t min_margin_us = 0;
        uint32_t updates = 0;
        uint32_t max_cycles = 0;
        uint64_t total_cycles = 0;
        uint32_t late_updates = 0;
        uint32_t max_interval_us = 0;
    };

    timing get_timing();
    bool init(const config &settings = {});
    struct pair { int32_t left, right; };
    pair forward_pair(int32_t left_raw, int32_t right_raw);
    void set_target(int32_t left_mV, int32_t right_mV, bool enabled, int32_t bus_mV);
}

#endif
