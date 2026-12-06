#include "wheel.h"
#include "esp_log.h"

#include "hw/sensor.h"
#include "hw/battery.h"
#include "board.h"
#include "wheel_math.h"
#include "soc/mcpwm_struct.h"
#include "soc/gpio_struct.h"
#include "esp_attr.h"
#include "sys_time.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace wheel
{
    namespace
    {
        constexpr int32_t POLE_PAIRS = 7;
        constexpr uint64_t ENCODER_TIMEOUT_US = 5000;
        constexpr uint64_t COMMAND_TIMEOUT_US = 20000;
        constexpr uint32_t MAX_PREDICT_US = 1000;
        constexpr uint32_t DIRECTION_STEPS = 500;
        constexpr int32_t DIRECTION_MIN_COUNT = 41;
        constexpr uint32_t ZERO_SAMPLES = 32;

        config settings;
        int32_t alignment_uq = 0;
        timing stats;
        portMUX_TYPE timing_lock = portMUX_INITIALIZER_UNLOCKED;

        struct context
        {
            gpio_num_t enable_pin;
            const gpio_num_t *pwm_pins;
            sensor::encoder_data sensor::encoders::*encoder;
            mcpwm_cmpr_handle_t comparators[3] = {};
            int8_t direction = 0;
            uint16_t zero_phase = 0;
            uint64_t last_encoder_us = 0;
            bool enabled = false;
        };

        context left{board::left_enable, board::left_pwm,
            &sensor::encoders::left_encoder};
        context right{board::right_enable, board::right_pwm,
            &sensor::encoders::right_encoder};

        struct command
        {
            int32_t left_q15 = 0;
            int32_t right_q15 = 0;
            uint64_t timestamp_us = 0;
            bool enabled = false;
        };

        portMUX_TYPE command_lock = portMUX_INITIALIZER_UNLOCKED;
        command target;
        mcpwm_timer_handle_t timer = nullptr;
        volatile bool calibrated = false;
        constexpr unsigned ENABLE_MASK = (1U << board::left_enable) | (1U << board::right_enable);
        constexpr unsigned PWM_PERIOD_US = 50;

        bool on_pwm_empty(mcpwm_timer_handle_t, const mcpwm_timer_event_data_t *, void *);

        void write_pwm(const context &motor, const pwm_values &values)
        {
            for(unsigned i = 0; i < 3; ++i)
            {
                ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(motor.comparators[i], values.phase[i]));
            }
        }

        void output(const context &motor, int32_t uq, uint16_t angle)
        {
            write_pwm(motor, modulate(uq, angle));
        }

        /**
         * @brief 关闭驱动并将三相占空比恢复到中点
         *
         * @param[in, out] motor 电机上下文
         */
        void disable(context &motor)
        {
            if(!motor.enabled){return;}
            gpio_set_level(motor.enable_pin, 0);
            motor.enabled = false;
            output(motor, 0, 0);
        }

        /**
         * @brief 初始化双电机共用的 20 kHz 中心对齐 PWM
         *
         * @return true 初始化成功
         * @return false PWM 资源初始化失败
         */
        bool init_pwm()
        {
            gpio_set_level(left.enable_pin, 0);
            gpio_set_level(right.enable_pin, 0);
            gpio_config_t pins{};
            pins.pin_bit_mask =
                (static_cast<uint64_t>(1) << left.enable_pin) |
                (static_cast<uint64_t>(1) << right.enable_pin);
            pins.mode = GPIO_MODE_OUTPUT;
            if(gpio_config(&pins) != ESP_OK){return false;}

            mcpwm_timer_config_t timer_config{};
            timer_config.group_id = 0;
            timer_config.intr_priority = 3;
            timer_config.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
            timer_config.resolution_hz = 80000000;
            timer_config.count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN;
            timer_config.period_ticks = PWM_PEAK * 2;
            if(mcpwm_new_timer(&timer_config, &timer) != ESP_OK){return false;}

            mcpwm_operator_config_t operator_config{};
            operator_config.group_id = 0;
            mcpwm_comparator_config_t compare_config{};
            compare_config.flags.update_cmp_on_tez = true;

            for(uint32_t phase = 0; phase < 3; phase++)
            {
                mcpwm_oper_handle_t oper = nullptr;
                if(mcpwm_new_operator(&operator_config, &oper) != ESP_OK ||
                   mcpwm_operator_connect_timer(oper, timer) != ESP_OK)
                {
                    return false;
                }

                context *motors[2] = {&left, &right};
                for(context *motor : motors)
                {
                    if(mcpwm_new_comparator(oper, &compare_config,
                            &motor->comparators[phase]) != ESP_OK ||
                       mcpwm_comparator_set_compare_value(
                            motor->comparators[phase], PWM_PEAK / 2) != ESP_OK)
                    {
                        return false;
                    }

                    mcpwm_generator_config_t gen_config{};
                    gen_config.gen_gpio_num = motor->pwm_pins[phase];
                    mcpwm_gen_handle_t gen = nullptr;
                    if(mcpwm_new_generator(oper, &gen_config, &gen) != ESP_OK ||
                       mcpwm_generator_set_action_on_timer_event(gen,
                            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)) != ESP_OK ||
                       mcpwm_generator_set_action_on_compare_event(gen,
                            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                motor->comparators[phase], MCPWM_GEN_ACTION_LOW)) != ESP_OK ||
                       mcpwm_generator_set_action_on_compare_event(gen,
                            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN,
                                motor->comparators[phase], MCPWM_GEN_ACTION_HIGH)) != ESP_OK)
                    {
                        return false;
                    }
                }
            }

            mcpwm_timer_event_callbacks_t callbacks{};
            callbacks.on_empty = on_pwm_empty;
            if(mcpwm_timer_register_event_callbacks(timer, &callbacks, nullptr) != ESP_OK)
            {
                return false;
            }

            return mcpwm_timer_enable(timer) == ESP_OK &&
                mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP) == ESP_OK;
        }

        /**
         * @brief 等待当前电机的新编码器样本并更新母线电压
         *
         * @param[in, out] motor 电机上下文
         * @param[out] next 新编码器样本
         * @param[in] timeout_ms 最长等待时间
         *
         * @return true 收到新鲜样本
         * @return false 等待或编码器超时、母线电压无效
         */
        bool wait_encoder(context &motor, sensor::encoder_data &next, uint32_t timeout_ms)
        {
            const uint64_t deadline =
                sys_time::get_us_tick() + static_cast<uint64_t>(timeout_ms) * 1000;
            while(sys_time::get_us_tick() < deadline)
            {
                const sensor::encoders snapshot = sensor::get_encoders();
                next = snapshot.*motor.encoder;
                const uint64_t now_us = sys_time::get_us_tick();
                const auto supply = battery::get();
                if(!supply.valid || supply.low){return false;}
                alignment_uq = normalize_mV(3000, supply.q15_per_mV);
                if(next.timestamp_us != 0 &&
                   next.timestamp_us != motor.last_encoder_us &&
                   now_us >= next.timestamp_us &&
                   now_us - next.timestamp_us <= ENCODER_TIMEOUT_US)
                {
                    motor.last_encoder_us = next.timestamp_us;
                    return true;
                }
                if(motor.enabled && motor.last_encoder_us != 0 &&
                   now_us - motor.last_encoder_us > ENCODER_TIMEOUT_US)
                {
                    return false;
                }
                vTaskDelay(1);
            }
            return false;
        }

        /**
         * @brief 按实测母线电压保持对齐电角度并持续检查编码器
         *
         * @param[in, out] motor 电机上下文
         * @param[out] encoder 最后一个编码器样本
         * @param[in] duration_ms 保持时间
         *
         * @return true 持续收到新鲜样本
         * @return false 编码器超时或母线电压无效
         */
        bool hold_encoder(context &motor, sensor::encoder_data &encoder,
            uint32_t duration_ms)
        {
            const uint64_t deadline =
                sys_time::get_us_tick() + static_cast<uint64_t>(duration_ms) * 1000;
            while(sys_time::get_us_tick() < deadline)
            {
                if(!wait_encoder(motor, encoder, 20)){return false;}
                output(motor, alignment_uq, 0xC000);
            }
            return true;
        }

        /**
         * @brief 扫描电角度并校准编码器方向与零电角
         *
         * @param[in, out] motor 电机上下文
         *
         * @return true 校准成功
         * @return false 编码器超时、母线电压无效或方向扫描失败
         */
        bool calibrate(context &motor)
        {
            sensor::encoder_data encoder;
            if(!wait_encoder(motor, encoder, 100)){return false;}

            output(motor, alignment_uq, 0xC000);
            sys_time::delay_us(60);     // 等待三相比较值在 PWM 零点装载。
            gpio_set_level(motor.enable_pin, 1);
            motor.enabled = true;
            if(!hold_encoder(motor, encoder, 300)){return false;}

            const int32_t start_count = encoder.full_count;
            for(uint32_t step = 0; step <= DIRECTION_STEPS; step++)
            {
                const uint16_t phase = static_cast<uint16_t>(
                    0xC000 + step * 65536 / DIRECTION_STEPS);
                output(motor, alignment_uq, phase);
                vTaskDelay(pdMS_TO_TICKS(2));
                if(!wait_encoder(motor, encoder, 20)){return false;}
            }

            const int32_t forward_count = encoder.full_count;
            for(int32_t step = DIRECTION_STEPS; step >= 0; step--)
            {
                const uint16_t phase = static_cast<uint16_t>(
                    0xC000 + static_cast<uint32_t>(step) * 65536 / DIRECTION_STEPS);
                output(motor, alignment_uq, phase);
                vTaskDelay(pdMS_TO_TICKS(2));
                if(!wait_encoder(motor, encoder, 20)){return false;}
            }

            const int32_t forward_delta = forward_count - start_count;
            const int32_t reverse_delta = encoder.full_count - forward_count;
            if(forward_delta >= DIRECTION_MIN_COUNT && reverse_delta <= -DIRECTION_MIN_COUNT)
            {
                motor.direction = 1;
            }
            else if(forward_delta <= -DIRECTION_MIN_COUNT && reverse_delta >= DIRECTION_MIN_COUNT)
            {
                motor.direction = -1;
            }
            else
            {
                return false;
            }

            output(motor, alignment_uq, 0xC000);
            if(!hold_encoder(motor, encoder, 300)){return false;}

            int64_t sum = 0;
            for(uint32_t i = 0; i < ZERO_SAMPLES; i++)
            {
                if(!wait_encoder(motor, encoder, 20)){return false;}
                sum += static_cast<int64_t>(encoder.full_count) * 16;
            }

            motor.zero_phase = static_cast<uint16_t>(
                static_cast<int32_t>(motor.direction) * POLE_PAIRS * (sum / ZERO_SAMPLES));
            ESP_LOGI("wheel", "GPIO %d direction %d zero %u/65536", motor.enable_pin, motor.direction, motor.zero_phase);
            return true;
        }

        /**
         * @brief 根据新鲜编码器样本计算电压并更新当前电机
         *
         * @param[in, out] motor 电机上下文
         * @param[in] encoder 编码器样本
         * @param[in] uq 归一化 q 轴电压，Q15
         * @param[in] now_us 当前时间，单位 us
         */
        pwm_values IRAM_ATTR wheel_pwm(const context &motor, const sensor::encoder_data &encoder,
            int32_t uq, uint64_t now_us)
        {
            const uint32_t age_us = static_cast<uint32_t>(
                now_us - encoder.timestamp_us > MAX_PREDICT_US ?
                MAX_PREDICT_US : now_us - encoder.timestamp_us);
            const int32_t advance = static_cast<int32_t>(
                (static_cast<int64_t>(encoder.speed_mrad_s) * age_us * 175) >> 24);
            const uint16_t mechanical = static_cast<uint16_t>(
                (static_cast<uint32_t>(encoder.full_count) << 4) + advance);
            const uint16_t electrical = static_cast<uint16_t>(
                motor.direction * POLE_PAIRS * static_cast<int32_t>(mechanical) - motor.zero_phase);

            return modulate(uq, electrical);
        }

        bool prepare()
        {
            const uint64_t deadline = sys_time::get_us_tick() + 1000000;
            while(!battery::get().valid)
            {
                if(sys_time::get_us_tick() >= deadline){return false;}
                vTaskDelay(pdMS_TO_TICKS(10));
            }

            if(battery::get().low || !init_pwm()){return false;}

            context *motors[2] = {&left, &right};
            for(context *motor : motors)
            {
                const bool calibrated = calibrate(*motor);
                disable(*motor);
                if(!calibrated)
                {
                    mcpwm_timer_start_stop(timer, MCPWM_TIMER_STOP_EMPTY);
                    return false;
                }
            }

            return true;
        }

        bool IRAM_ATTR on_pwm_empty(mcpwm_timer_handle_t, const mcpwm_timer_event_data_t *, void *)
        {
            static bool alternate = false;
            static uint64_t enable_after_us = 0;
            static uint64_t last_commit_us = 0;
            alternate = !alternate;
            if(!alternate || !calibrated){return false;}

            const uint64_t entry_us = sys_time::get_us_tick();
            mcpwm_timer_status_reg_t phase;
            phase.val = MCPWM0.timer[0].timer_status.val;
            const unsigned ticks = phase.timer_direction ? phase.timer_value : 2 * PWM_PEAK - phase.timer_value;
            const uint64_t load_us = entry_us + ticks / 80;
            portENTER_CRITICAL_ISR(&command_lock);
            const command current = target;
            portEXIT_CRITICAL_ISR(&command_lock);
            const auto enc = sensor::get_encoders();
            const uint64_t now = sys_time::get_us_tick();
            if(!current.enabled || now - current.timestamp_us > COMMAND_TIMEOUT_US ||
               !enc.left_encoder.timestamp_us || !enc.right_encoder.timestamp_us ||
               now - enc.left_encoder.timestamp_us > ENCODER_TIMEOUT_US ||
               now - enc.right_encoder.timestamp_us > ENCODER_TIMEOUT_US)
            {
                last_commit_us = 0;
                GPIO.out_w1tc = ENABLE_MASK;
                left.enabled = right.enabled = false;
                enable_after_us = 0;
                return false;
            }

            if(enable_after_us)
            {
                if(now < enable_after_us){return false;}
                GPIO.out_w1ts = ENABLE_MASK;
                left.enabled = right.enabled = true;
                enable_after_us = 0;
            }

            const auto l = wheel_pwm(left, enc.left_encoder, current.left_q15, load_us);
            const auto r = wheel_pwm(right, enc.right_encoder, current.right_q15, load_us);
            // Operators are allocated in phase order, comparator A left and B right.
            MCPWM0.update_cfg.global_up_en = 0;
            for(unsigned i = 0; i < 3; ++i)
            {
                MCPWM0.operators[i].timestamp[0].val = l.phase[i];
                MCPWM0.operators[i].timestamp[1].val = r.phase[i];
            }
            MCPWM0.update_cfg.global_up_en = 1;
            const uint64_t committed = sys_time::get_us_tick();
            const int32_t margin = static_cast<int32_t>(load_us - committed);
            portENTER_CRITICAL_ISR(&timing_lock);
            if(!stats.updates || margin < stats.min_margin_us){stats.min_margin_us = margin;}
            const uint32_t interval = static_cast<uint32_t>(committed - last_commit_us);
            if(last_commit_us && interval > stats.max_interval_us){stats.max_interval_us = interval;}
            last_commit_us = committed;
            ++stats.updates;
            if(margin <= 0){++stats.late_updates;}
            portEXIT_CRITICAL_ISR(&timing_lock);
            if(!left.enabled){enable_after_us = committed + PWM_PERIOD_US + 1;}
            return false;
        }

        void task(void *caller)
        {
            calibrated = prepare();
            xTaskNotify(static_cast<TaskHandle_t>(caller), calibrated ? 1 : 2, eSetValueWithOverwrite);
            vTaskDelete(nullptr);
        }
    }

    bool init(const config &next_settings)
    {
        settings = next_settings;
        if(xTaskCreatePinnedToCore(task, "wheel", 4096, xTaskGetCurrentTaskHandle(),
            6, nullptr, 1) != pdPASS){return false;}
        uint32_t result;
        xTaskNotifyWait(0, UINT32_MAX, &result, portMAX_DELAY);
        return result == 1;
    }

    timing get_timing()
    {
        portENTER_CRITICAL(&timing_lock);
        const timing result = stats;
        portEXIT_CRITICAL(&timing_lock);
        return result;
    }

    pair forward_pair(int32_t left_raw, int32_t right_raw)
    {
        return {settings.left_wheel_direction * left.direction * left_raw,
                settings.right_wheel_direction * right.direction * right_raw};
    }

    /**
     * @brief 提交车体前向为正的左右轮电压目标与使能状态
     *
     * @param[in] left_mV 左电机目标电压，单位 mV
     * @param[in] right_mV 右电机目标电压，单位 mV
     * @param[in] enabled 是否使能输出
     */
    void set_target(int32_t left_mV, int32_t right_mV, bool enabled, float q15_per_mV)
    {
        const int32_t left_q15 = normalize_mV(left_mV, q15_per_mV);
        const int32_t right_q15 = normalize_mV(right_mV, q15_per_mV);
        const uint64_t now_us = sys_time::get_us_tick();
        portENTER_CRITICAL(&command_lock);
        target.left_q15 = settings.left_wheel_direction * left_q15;
        target.right_q15 = settings.right_wheel_direction * right_q15;
        target.timestamp_us = now_us;
        target.enabled = enabled && q15_per_mV > 0.0f;
        portEXIT_CRITICAL(&command_lock);
    }
}
