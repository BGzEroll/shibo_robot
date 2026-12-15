#include "leg.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace leg
{
    namespace
    {
        struct command
        {
            leg_servo::command left{};
            leg_servo::command right{};
            uint8_t mode = 0;
            uint32_t pose_sequence = 0;
            uint32_t mode_sequence = 0;
        };

        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        command target;
        package latest;

        int position_count(const leg_servo::state &s)
        {
            return lroundf(s.position_rad * (4096.0f / 6.28318530718f));
        }

        bool center_on_boot()
        {
            if(!leg_servo::set_torque_mode(0, 0)){return false;}
            vTaskDelay(pdMS_TO_TICKS(250));
            leg_servo::state left{}, right{};
            if(!leg_servo::read_feedback(left, right)){return false;}
            const int before_left = position_count(left), before_right = position_count(right);
            vTaskDelay(pdMS_TO_TICKS(100));
            if(!leg_servo::read_feedback(left, right) || left.moving || right.moving ||
               left.status_bits || right.status_bits || abs(position_count(left) - before_left) > 2 ||
               abs(position_count(right) - before_right) > 2){return false;}

            if(!leg_servo::calibrate_middle(leg_servo::side::left)){return false;}
            vTaskDelay(pdMS_TO_TICKS(20));
            if(!leg_servo::calibrate_middle(leg_servo::side::right)){return false;}
            vTaskDelay(pdMS_TO_TICKS(50));
            if(!leg_servo::set_torque_mode(0, 0) || !leg_servo::read_feedback(left, right)){return false;}
            const int after_left = position_count(left), after_right = position_count(right);
            std::printf("STS center: L %d -> %d, R %d -> %d\n", before_left, after_left, before_right, after_right);
            return !left.status_bits && !right.status_bits &&
                abs(after_left - 2048) <= 3 && abs(after_right - 2048) <= 3;
        }

        /**
         * @brief 作为舵机串口唯一所有者，每 10 ms 写目标、每 20 ms 读取反馈
         */
        void task(void *)
        {
            uint32_t pose_sequence = 0;
            uint32_t mode_sequence = UINT32_MAX;
            uint32_t ticks = 0;
            package state;
            TickType_t wake = xTaskGetTickCount();

            while(true)
            {
                portENTER_CRITICAL(&lock);
                const command current = target;
                portEXIT_CRITICAL(&lock);

                bool written = true;
                const bool mode_changed = current.mode_sequence != mode_sequence;
                if(current.mode == 1 && (mode_changed || current.pose_sequence != pose_sequence))
                {
                    // Load this start's target before enabling position control.
                    written = leg_servo::set_target(current.left, current.right);
                    if(written){pose_sequence = current.pose_sequence;}
                }
                if(mode_changed && written)
                {
                    written = leg_servo::set_torque_mode(current.mode, current.mode);
                    if(written){mode_sequence = current.mode_sequence;}
                }

                if((ticks++ % 2) == 0)
                {
                    leg_servo::read_feedback(state.left, state.right);
                }
                state.io_failed = !written;

                portENTER_CRITICAL(&lock);
                latest = state;
                portEXIT_CRITICAL(&lock);

                vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
            }
        }
    }

    /**
     * @brief 初始化腿部舵机并启动串口任务
     *
     * @return true 腿部任务已启动
     * @return false 串口初始化或任务创建失败
     */
    bool init()
    {
        return leg_servo::init() && center_on_boot() && xTaskCreatePinnedToCore(
            task, "leg", 4096, nullptr, 2, nullptr, 0) == pdPASS;
    }

    /**
     * @brief 获取缓存的左右腿反馈和模型高度
     *
     * @return 最新腿部反馈、模型高度及通信、校准状态
     */
    package get()
    {
        portENTER_CRITICAL(&lock);
        package snapshot = latest;
        portEXIT_CRITICAL(&lock);

        return snapshot;
    }

    // 双轮平衡时以实际位置接管，再沿机构的镜像方向微调。
    void nudge_fixed_pose(int16_t delta)
    {
        portENTER_CRITICAL(&lock);
        if(latest.left.valid && latest.right.valid && !latest.left.status_bits && !latest.right.status_bits)
        {
            const bool stepping = delta != 0 && target.mode == 1;
            int left = stepping ? target.left.position : position_count(latest.left);
            int right = stepping ? target.right.position : position_count(latest.right);
            if(delta != 0)
            {
                left = std::clamp(left + delta, 2048, int(LEG_LEFT_MAX));
                right = std::clamp(right - delta, int(LEG_RIGHT_MAX), 2048);
            }
            target.left = {static_cast<int16_t>(left), 100, 10};
            target.right = {static_cast<int16_t>(right), 100, 10};
            ++target.pose_sequence;
            if(target.mode != 1){target.mode = 1; ++target.mode_sequence;}
        }
        portEXIT_CRITICAL(&lock);
    }

    /**
     * @brief 提交左右腿共同的工作模式
     *
     * @param[in] mode 工作模式：0 关闭、1 位置、2 阻尼
     */
    void set_mode(uint8_t mode)
    {
        portENTER_CRITICAL(&lock);
        if(target.mode != mode)
        {
            target.mode = mode;
            target.mode_sequence++;
        }
        portEXIT_CRITICAL(&lock);
    }

}
