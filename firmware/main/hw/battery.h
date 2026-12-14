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
    };

    bool init();
    state get();
}

#endif
