#include "aux_servo.h"
#include "board.h"

#include "driver/ledc.h"
#include <algorithm>

namespace aux_servo
{
    namespace
    {
        bool ready = false;

        /**
         * @brief 以 50 Hz、540 至 2600 us 脉宽驱动固定 PWM 舵机
         *
         * @param[in] channel LEDC 通道
         * @param[in] angle_deg 目标角度，单位 °
         */
        void set(ledc_channel_t channel, uint16_t angle_deg)
        {
            if(!ready){return;}

            angle_deg = std::min<uint16_t>(angle_deg, 180);
            const uint32_t pulse_us = 540 + angle_deg * 2060 / 180;
            const uint32_t duty = pulse_us * 65536 / 20000;

            ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
        }
    }

    /**
     * @brief 关闭挡板控制信号；轮足版初始化摄像头舵机
     *
     * @return true 对应的 PWM 通道初始化成功
     * @return false LEDC 定时器或通道配置失败
     */
    bool init()
    {
        // H10 继续供电，信号脚保持低电平，挡板由手动定位。
        gpio_config_t front{};
        front.pin_bit_mask = 1ULL << GPIO_NUM_15;
        front.mode = GPIO_MODE_OUTPUT;
        if(gpio_set_level(GPIO_NUM_15, 0) != ESP_OK || gpio_config(&front) != ESP_OK){return false;}
        if(!board::drive_servos){return true;}

        ledc_timer_config_t timer{};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_16_BIT;
        timer.timer_num = LEDC_TIMER_0;
        timer.freq_hz = 50;
        timer.clk_cfg = LEDC_AUTO_CLK;
        if(ledc_timer_config(&timer) != ESP_OK){return false;}

        ledc_channel_config_t channel{};
        channel.gpio_num = GPIO_NUM_4;
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = LEDC_CHANNEL_0;
        channel.timer_sel = LEDC_TIMER_0;
        channel.duty = 1570 * 65536 / 20000;
        if(ledc_channel_config(&channel) != ESP_OK){return false;}

        ready = true;
        return true;
    }

    /**
     * @brief 设置摄像头舵机角度
     *
     * @param[in] angle_deg 目标角度，单位 °
     */
    void set_camera(uint16_t angle_deg)
    {
        set(LEDC_CHANNEL_0, angle_deg);
    }

}
