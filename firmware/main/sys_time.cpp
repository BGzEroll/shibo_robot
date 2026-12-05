#include "sys_time.h"

#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"

namespace sys_time
{
    /**
     * @brief 延迟指定微秒数
     *
     * @param duration_us 延迟时长，单位微秒
     */
    void delay_us(uint32_t duration_us)
    {
        if(duration_us == 0){return;}
        esp_rom_delay_us(duration_us);
    }

    /**
     * @brief 获取定时器微秒时基计数
     *
     * @return 定时器当前微秒计数值
     */
    uint64_t IRAM_ATTR get_us_tick()
    {
        return static_cast<uint64_t>(esp_timer_get_time());
    }

}
