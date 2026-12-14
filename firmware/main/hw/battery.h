#ifndef BATTERY_H
#define BATTERY_H
#include <stdint.h>

namespace battery
{
    struct state
    {
        float voltage_V = 0.0f;
        bool valid = false;
        bool low = true;
        int32_t bus_mV = 0;
        uint32_t timestamp_us = 0, frames = 0, overflows = 0;
    };

    bool init();
    state get();
}

#endif
