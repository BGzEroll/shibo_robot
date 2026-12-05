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
     * @brief 双轮版固定前挡板；轮足版初始化摄像头舵机
     *
     * @return true 对应的 PWM 通道初始化成功
     * @return false LEDC 定时器或通道配置失败
     */
    bool init()
    {
        ledc_timer_config_t timer{};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_16_BIT;
        timer.timer_num = LEDC_TIMER_0;
        timer.freq_hz = 50;
        timer.clk_cfg = LEDC_AUTO_CLK;
        if(ledc_timer_config(&timer) != ESP_OK){return false;}

        ledc_channel_config_t channel{};
        channel.gpio_num = board::drive_servos ? GPIO_NUM_4 : GPIO_NUM_15;
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = LEDC_CHANNEL_0;
        channel.timer_sel = LEDC_TIMER_0;
        // 双轮版 820 µs 对应实测 +28° 前支撑俯仰。首次输出即为固定目标。
        constexpr uint32_t front_support_us = 820;
        const uint32_t pulse_us = board::drive_servos ? 1570 : front_support_us;
        channel.duty = pulse_us * 65536 / 20000;
        if(ledc_channel_config(&channel) != ESP_OK){return false;}

        ready = board::drive_servos;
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
