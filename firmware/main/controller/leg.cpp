#include "leg.h"

#include "config.h"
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
            leg_servo::command left{LEG_LEFT_MIN, 450, 250};
            leg_servo::command right{LEG_RIGHT_MIN, 450, 250};
            uint8_t mode = 0;
            uint32_t pose_sequence = 0;
            uint32_t mode_sequence = 0;
            uint32_t calibration_sequence = 0;
        };

        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        command target;
        package latest;

        float height_base = 20.0f;
        float roll_target_deg = 0.0f;
        float roll_filtered_deg = 0.0f;
        float roll_integral = 0.0f;
        float roll_error = 0.0f;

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
            uint32_t calibration_sequence = 0;
            uint32_t ticks = 0;
            package state;
            const config::settings &settings = config::get();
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

                if(current.calibration_sequence != calibration_sequence)
                {
                    state.calibration_sent = false;
                    if(written && current.mode == 0)
                    {
                        const bool left_sent = leg_servo::calibrate_middle(leg_servo::side::left);
                        const bool right_sent = leg_servo::calibrate_middle(leg_servo::side::right);
                        state.calibration_sent = left_sent && right_sent;
                    }
                    written = state.calibration_sent && written;
                    calibration_sequence = current.calibration_sequence;
                }

                if((ticks++ % 2) == 0)
                {
                    leg_servo::read_feedback(state.left, state.right);
                    state.height_m = settings.balance.model_height_m;
                    if(settings.height_feedback)
                    {
                        const float angles[2] = {state.left.position_rad, state.right.position_rad};
                        const float *poly = settings.height_poly;
                        state.height_m = 0.0f;
                        for(float angle : angles)
                        {
                            const float count = fabsf(angle * (4096.0f / 6.28318530718f) - 2048.0f);
                            const float height = ((poly[0] * count + poly[1]) * count + poly[2]) * count + poly[3];
                            state.height_m += height * settings.height_com_scale + settings.height_com_offset_m;
                        }
                        state.height_m *= 0.5f;
                    }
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

    /**
     * @brief 清空控制任务持有的腿高和横滚 PID 状态
     */
    void reset()
    {
        height_base = 20.0f;
        roll_target_deg = 0.0f;
        roll_filtered_deg = 0.0f;
        roll_integral = 0.0f;
        roll_error = 0.0f;
    }

    /**
     * @brief 在控制任务中更新腿高、横滚 PID 并提交舵机目标
     *
     * @param[in] roll_rad 横滚角，单位 rad
     * @param[in] height_direction 腿部伸缩调整方向，范围 -1 到 1
     * @param[in] roll_direction 横滚目标调整方向，范围 -1 到 1
     * @param[in] reset_pose 是否恢复默认腿高和横滚目标
     * @param[in] tick_ms 更新周期，单位 ms
     */
    void update(float roll_rad, int8_t height_direction, int8_t roll_direction,
        bool reset_pose, uint32_t tick_ms)
    {
        const config::settings &settings = config::get();
        const float dt = tick_ms * 0.001f;
        if(reset_pose){reset();}

        height_base = std::clamp(height_base + height_direction * 25.0f * dt, -10.0f, 52.0f);
        roll_target_deg = std::clamp(roll_target_deg + roll_direction * 25.0f * dt, -15.0f, 15.0f);
        roll_filtered_deg += dt / (0.3f + dt) * (roll_rad * 180.0f / 3.14159265359f - roll_filtered_deg);

        const float error = roll_filtered_deg - roll_target_deg;
        roll_integral = std::clamp(roll_integral + settings.roll_i * error * dt,
            -settings.roll_limit_count, settings.roll_limit_count);
        const float correction = std::clamp(settings.roll_p * error + roll_integral +
            settings.roll_d * (error - roll_error) / dt, -settings.roll_limit_count, settings.roll_limit_count);
        roll_error = error;

        const float bend = 8.4f * (30.0f - height_base);
        set_pose(static_cast<int16_t>(std::clamp(2048.0f + bend - correction, 2088.0f, 2398.0f)),
            static_cast<int16_t>(std::clamp(2048.0f - bend - correction, 1698.0f, 2008.0f)), 1000, 0);
    }

    /**
     * @brief 在固定机构范围内提交左右腿目标位置
     *
     * @param[in] left 左腿位置，单位编码器计数
     * @param[in] right 右腿位置，单位编码器计数
     * @param[in] speed STS 舵机速度值
     * @param[in] acceleration STS 舵机加速度值
     */
    void set_pose(int16_t left, int16_t right, uint16_t speed, uint8_t acceleration)
    {
        // 允许坐下中位到跳跃伸展位置，禁止越过固定机构边界。
        left = std::clamp<int16_t>(left, 2048, LEG_LEFT_MAX + 20);
        right = std::clamp<int16_t>(right, LEG_RIGHT_MAX - 20, 2048);

        portENTER_CRITICAL(&lock);
        if(target.left.position != left || target.right.position != right ||
           target.left.speed != speed || target.right.speed != speed ||
           target.left.acceleration != acceleration || target.right.acceleration != acceleration)
        {
            target.left = {left, speed, acceleration};
            target.right = {right, speed, acceleration};
            target.pose_sequence++;
        }
        portEXIT_CRITICAL(&lock);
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

    /**
     * @brief 请求将左右腿当前位置分别设为中位，每次调用提交一次校准
     */
    void calibrate_middle()
    {
        portENTER_CRITICAL(&lock);
        target.calibration_sequence++;
        portEXIT_CRITICAL(&lock);
    }
}
