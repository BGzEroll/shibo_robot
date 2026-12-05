#ifndef SYS_TIME_H
#define SYS_TIME_H

#include <stdint.h>

namespace sys_time
{
    void delay_us(uint32_t duration_us);
    uint64_t get_us_tick();
}

#endif
