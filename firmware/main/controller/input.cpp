#include "input.h"

#include "config.h"
#include "hw/gamepad.h"
#include "sys_time.h"
#include <cmath>
#include <cstring>

namespace control::input_router
{
    namespace
    {
        input_source previous_source = input_source::NONE;
        uint32_t previous_stream = 0;
        uint16_t press_count[16] = {};
        bool was_fresh = false;

        /**
         * @brief 去除摇杆死区并重新归一化输入
         *
         * @param[in] value 原始摇杆输入，范围 -1 至 1
         *
         * @return 死区处理后的摇杆输入
         */
        float axis(float value)
        {
            return fabsf(value) <= 0.05f ? 0.0f : copysignf((fabsf(value) - 0.05f) / 0.95f, value);
        }
    }

    /**
     * @brief 初始化输入来源和按键边沿状态
     */
    void init()
    {
        previous_source = input_source::NONE;
        previous_stream = 0;
        memset(press_count, 0, sizeof(press_count));
        was_fresh = false;
    }

    /**
     * @brief 优先读取 Xbox 输入，切换来源或恢复连接时丢弃历史按键
     *
     * @param[out] out 本周期控制输入
     */
    void update(control_input &out)
    {
        out = {};
        remote_input snapshot;
        if(gamepad::connected())
        {
            out.source = input_source::XBOX;
            gamepad::get(snapshot);
        }
        else
        {
            out.source = input_source::HOST;
            host::get_input(snapshot);
        }

        const uint64_t now = sys_time::get_us_tick();
        out.timestamp_us = snapshot.timestamp_us;
        out.fresh = snapshot.valid && (now - snapshot.timestamp_us) <= 250000;

        const bool continuous = was_fresh && out.fresh && previous_source == out.source &&
            previous_stream == snapshot.stream_id;
        for(uint32_t i = 0; i < 16; i++)
        {
            if(continuous && press_count[i] != snapshot.press_count[i]){out.pressed |= 1 << i;}
            press_count[i] = snapshot.press_count[i];
        }
        previous_source = out.source;
        previous_stream = snapshot.stream_id;
        was_fresh = out.fresh;

        if(!out.fresh){return;}

        const config::settings &settings = config::get();
        out.held = snapshot.buttons;
        out.linear = axis(snapshot.axes[1]) * settings.max_linear_m_s;
        if(board::drive_servos && out.linear < 0.0f){out.linear *= 0.8f;}
        out.yaw = -axis(snapshot.axes[2]) * settings.max_yaw_rad_s;
    }
}
