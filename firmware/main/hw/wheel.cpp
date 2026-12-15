#include "wheel.h"
#include "snapshot.h"
#include "esp_log.h"
#include "esp_cpu.h"
#ifdef SHIBO_SPEED_BENCH
#include "freertos/FreeRTOS.h"
#include "esp_freertos_hooks.h"
#endif
#include "xtensa_context.h"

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
        constexpr uint32_t DIRECTION_STEPS = 500;
        constexpr int32_t DIRECTION_MIN_COUNT = 41;
        constexpr uint32_t ZERO_SAMPLES = 32;

        config settings;
        int32_t alignment_uq = 0;
        timing stats;
        snapshot<timing> published_stats;
        snapshot<feedback> outputs;
        dual_drive drive;
        unsigned foc_div = 20/rates{}.foc_khz, pi_div = rates{}.foc_khz/rates{}.pi_khz;
        int32_t ceiling;
        std::atomic<TaskHandle_t> waiter{nullptr};
#ifdef SHIBO_SPEED_BENCH
        bool shadow = false;
        uint32_t histogram[401];
        unsigned predict_speed = 1;
        volatile uint32_t tick_cycle;
        uint32_t last_latch;
        interrupt_sample stalls[8];
        unsigned stall_count;
        void IRAM_ATTR record_tick(){tick_cycle = esp_cpu_get_cycle_count();}
#endif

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
            uint64_t timestamp_us;
            mode active;
            speed_target l, r;
            pair voltage;
            int32_t bus_mV, limit_mV;
        };

        snapshot<command> commands;
        mcpwm_timer_handle_t timer = nullptr;
        std::atomic<bool> calibrated{false};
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
                alignment_uq = normalize_mV(3000, supply.bus_mV);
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

        rotor IRAM_ATTR forward(const sensor::encoder_data &x, sensor::rotor_state p, int sign)
        {
            return {x.full_count*sign, p.speed_mrad_s*sign, x.accel_rad_s2*sign,
                p.age_us, uint16_t(p.phase*sign)};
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

        bool IRAM_ATTR update(bool publish)
        {
            static uint64_t enable_after_us, last_commit_us, last_pi;
            static command current{};
            static sensor::encoders enc;
            static uint32_t command_seq;
            static unsigned divider;
            static mode previous;
            const uint64_t entry = sys_time::get_us_tick();
            mcpwm_timer_status_reg_t phase;
            const uint32_t sampled_cycles = esp_cpu_get_cycle_count();
            phase.val = MCPWM0.timer[0].timer_status.val;
            const unsigned ticks = phase.timer_direction ? phase.timer_value : 2*PWM_PEAK-phase.timer_value;
            const uint64_t load = entry + ticks/80;
            const auto sync = esp_cpu_get_cycle_count();
            if(!commands.read(current,&command_seq)){++stats.retries;}
            if(!sensor::read_encoders(enc)){++stats.retries;}
            const uint32_t cost = esp_cpu_get_cycle_count()-sync;
            auto lp = sensor::predict(enc.left_encoder, load);
            auto rp = sensor::predict(enc.right_encoder, load);
#ifdef SHIBO_SPEED_BENCH
            if(current.active == mode::velocity && !predict_speed)
            {
                lp.speed_mrad_s = enc.left_encoder.speed_mrad_s;
                rp.speed_mrad_s = enc.right_encoder.speed_mrad_s;
            }
#endif
            const int ls=settings.left_wheel_direction*left.direction;
            const int rs=settings.right_wheel_direction*right.direction;
            // 命令写者与 ISR 均在 core 0，进入 ISR 后不会出现更新的任务命令。
            const uint64_t now = entry;
            uint32_t faults = 0;
            if(current.active!=mode::disabled && now-current.timestamp_us > COMMAND_TIMEOUT_US){faults |= command_expired;}
            if(!lp.valid || !rp.valid){faults |= encoder_expired;}
            if(current.active!=mode::disabled && current.bus_mV<=0){faults |= bus_invalid;}
            if(current.active == mode::disabled || faults)
            {
                GPIO.out_w1tc = ENABLE_MASK;
                left.enabled = right.enabled = false;
                enable_after_us = last_commit_us = 0;
                if(previous != mode::disabled)
                {
                    if(current.active!=mode::disabled && faults){++stats.stale;}
                    drive.reset();
                    previous = mode::disabled;
                    published_stats.publish(stats);
                }
                if(publish)
                {
                    outputs.publish({load,forward(enc.left_encoder,lp,ls),forward(enc.right_encoder,rp,rs),
                        {},{},{},current.bus_mV,mode::disabled,faults});
                }
                return false;
            }
            if(enable_after_us && now >= enable_after_us)
            {
#ifdef SHIBO_SPEED_BENCH
                if(!shadow)
#endif
                {GPIO.out_w1ts = ENABLE_MASK;}
                left.enabled = right.enabled = true;
                enable_after_us = 0;
            }
            if(previous != current.active)
            {
                drive.reset();
                divider = 0;
                last_pi = 0;
                previous = current.active;
            }
            const int32_t limit = current.limit_mV;
            drive_output u;
            if(current.active == mode::velocity)
            {
                uint32_t dt = 0;
                if(!divider)
                {
                    dt = last_pi ? std::min<uint64_t>(load-last_pi, 2000) : pi_div*foc_div*PWM_PERIOD_US;
                    last_pi = load;
                    ++stats.pi_updates;
                    divider = pi_div;
                }
                --divider;
                u = drive.step({current.l,lp.speed_mrad_s*ls,uint16_t(lp.phase*ls)},
                    {current.r,rp.speed_mrad_s*rs,uint16_t(rp.phase*rs)},dt,limit);
            }
            else
            {
                const auto a = current.voltage.left, b = current.voltage.right;
                u = {{a,std::clamp(a,-limit,limit),0,0},{b,std::clamp(b,-limit,limit),0,0}};
            }
            const auto a = modulate(settings.left_wheel_direction*normalize_mV(u.left.applied_mV, current.bus_mV),
                left.direction*POLE_PAIRS*lp.phase-left.zero_phase);
            const auto b = modulate(settings.right_wheel_direction*normalize_mV(u.right.applied_mV, current.bus_mV),
                right.direction*POLE_PAIRS*rp.phase-right.zero_phase);
            MCPWM0.update_cfg.global_up_en = 0;
            for(unsigned i=0; i<3; ++i)
            {
                MCPWM0.operators[i].timestamp[0].val = a.phase[i];
                MCPWM0.operators[i].timestamp[1].val = b.phase[i];
            }
            MCPWM0.update_cfg.global_up_en = 1;
            // 保留原微秒口径，另按 240 MHz 计数器量化剩余时间。读相位前取拍，保守计入 APB 延迟。
            const uint32_t elapsed = esp_cpu_get_cycle_count()-sampled_cycles;
            const uint32_t budget = 3*ticks;
            const int32_t slack = int32_t(budget)-int32_t(elapsed);
            if(!stats.updates || slack<stats.min_cycles)
            {
                stats.min_cycles=slack;
                stats.worst_budget=budget;
                stats.worst_compute=elapsed;
                // ESP32 三级向量将被抢占的异常帧保存在 EXCSAVE3。
                const XtExcFrame *frame;
                asm volatile("rsr.excsave3 %0" : "=a"(frame));
                stats.pc = frame->pc;
                stats.caller = frame->a0;
                stats.parent = reinterpret_cast<const uint32_t *>(frame->a1)[-4];
#ifdef SHIBO_SPEED_BENCH
                stats.worst_tick_age=sampled_cycles-tick_cycle;
#endif
            }
            if(slack<=0){++stats.cycle_late;}
#ifdef SHIBO_SPEED_BENCH
            // ESP32 level 3 的向量保存被抢占位置。只在写完比较值后记录。
            if(budget<3600 || slack<=0)
            {
                unsigned i=0;
                if(stall_count<8){i=stall_count++;}
                else
                {
                    for(unsigned j=1;j<8;++j)
                    {
                        if(stalls[j].budget>stalls[i].budget){i=j;}
                    }
                }
                if(!stalls[i].budget || int32_t(budget)<stalls[i].budget)
                {
                    uint32_t pc, ps;
                    asm volatile("rsr.epc3 %0" : "=a"(pc));
                    asm volatile("rsr.eps3 %0" : "=a"(ps));
                    // IDF 6.1.1 _xt_medint3 将异常帧基址保存在 EXCSAVE3。
                    // 窗口 ABI 的上一层返回地址在被抢占 SP 下方的保存区。
                    const XtExcFrame *frame;
                    asm volatile("rsr.excsave3 %0" : "=a"(frame));
                    const auto sp = reinterpret_cast<const uint32_t *>(frame->a1);
                    stalls[i]={pc,ps,sampled_cycles-tick_cycle,uint32_t(frame->a0),sp[-4],
                        int32_t(budget),int32_t(elapsed)};
                }
            }
            // 相位反推装载点，跨整周期的晚进入不会被下一周期的正余量掩盖。
            const uint32_t latch = sampled_cycles + budget;
            const uint32_t interval_cycles = latch-last_latch;
            const uint32_t expected = 12000*foc_div;
            if(last_commit_us)
            {
                if(interval_cycles > expected+6000){++stats.gaps;}
                if(interval_cycles < expected-6000){++stats.early;}
            }
            last_latch = latch;
            if(sampled_cycles-tick_cycle < 6000)
            {
                ++stats.near_tick;
                if(budget<3600){++stats.short_near_tick;}
            }
#endif
            const uint64_t committed = sys_time::get_us_tick();
            const int32_t margin = int32_t(load-committed);
            if(!left.enabled && !enable_after_us){enable_after_us = committed+PWM_PERIOD_US+1;}
            if(!stats.updates || margin < stats.min_margin_us){stats.min_margin_us = margin;}
            const uint32_t interval = committed-last_commit_us;
            if(last_commit_us && interval > stats.max_interval_us){stats.max_interval_us = interval;}
            last_commit_us = committed;
            if(!stats.updates || budget<stats.min_budget){stats.min_budget=budget;}
            if(budget<15*240){++stats.entry_under_15us;}
            if(elapsed>stats.max_compute){stats.max_compute=elapsed;}
            ++stats.updates;
            stats.sync_cycles += cost;
            if(cost>stats.sync_cycles_max){stats.sync_cycles_max=cost;}
            if(margin<=0){++stats.late_updates;}
            if(publish)
            {
                const bool velocity = current.active == mode::velocity;
                outputs.publish({load,forward(enc.left_encoder,lp,ls),forward(enc.right_encoder,rp,rs),
                    velocity ? current.l : speed_target{},
                    velocity ? current.r : speed_target{},u,current.bus_mV,current.active,0});
                published_stats.publish(stats);
            }
            return true;
        }

        bool IRAM_ATTR on_pwm_empty(mcpwm_timer_handle_t, const mcpwm_timer_event_data_t *, void *)
        {
            const uint32_t start=esp_cpu_get_cycle_count();
            static unsigned tick;
            if(!calibrated.load(std::memory_order_acquire)){return false;}
            if(++tick==20){tick=0;}
            if(foc_div!=1 && (tick&1)){return false;}
            const bool active=update(!tick);
            BaseType_t woken = pdFALSE;
            if(!tick)
            {
                if(auto task = waiter.load(std::memory_order_acquire)){vTaskNotifyGiveFromISR(task,&woken);}
            }
            if(active)
            {
                const uint32_t cycles=esp_cpu_get_cycle_count()-start;
                stats.total_cycles+=cycles;
                if(cycles>stats.max_cycles){stats.max_cycles=cycles;}
#ifdef SHIBO_SPEED_BENCH
                ++histogram[std::min<uint32_t>((cycles+31)/32,400)];
#endif
            }
            return woken==pdTRUE;
        }
    }

    bool init(const config &next_settings)
    {
        settings = next_settings;
        ceiling = int32_t(settings.voltage_limit_V*1000+0.5f);
        calibrated = prepare();
        return calibrated;
    }

#ifdef SHIBO_SPEED_BENCH
    // 只在驱动已关断后读取，下一段重新选最晚的八次。
    unsigned bench_interrupts(interrupt_sample *out)
    {
        const auto n=stall_count;
        for(unsigned i=0;i<n;++i){out[i]=stalls[i]; stalls[i]={};}
        stall_count=0;
        return n;
    }

    void bench_rate(unsigned pi, unsigned prediction)
    {
        pi_div = 20 / foc_div / pi;
        predict_speed = prediction;
    }

    bool bench_init(const config &cfg, rates clock, bool dry)
    {
        ESP_ERROR_CHECK(esp_register_freertos_tick_hook_for_cpu(record_tick,0));
        foc_div = 20/clock.foc_khz;
        pi_div = clock.foc_khz/clock.pi_khz;
        if(!dry){return init(cfg);}
        shadow = true;
        settings = cfg;
        ceiling = int32_t(settings.voltage_limit_V*1000+0.5f);
        left.direction = 1;
        right.direction = -1;
        calibrated = init_pwm();
        return calibrated;
    }
#endif

    void wait_tick()
    {
        waiter.store(xTaskGetCurrentTaskHandle(),std::memory_order_release);
        ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(6));
#ifdef SHIBO_SPEED_BENCH
        // 台架 app_main 还会读串口并在结束后删除自身，只在等待期间接收通知。
        waiter.store(nullptr,std::memory_order_release);
#endif
    }

    timing get_timing()
    {
        timing result{};
        published_stats.read(result);
#ifdef SHIBO_SPEED_BENCH
        // 台架端只在禁能后统计分位数。
        uint64_t n=0;
        for(unsigned i=0; i<=400; ++i)
        {
            n += histogram[i];
            if(!result.p99_cycles && n*100>=result.updates*99ULL){result.p99_cycles=i*32;}
            if(n*1000>=result.updates*999ULL){result.p999_cycles=i*32; break;}
        }
#endif
        return result;
    }

    bool read_feedback(feedback &out){return outputs.read(out);}

    pair forward_pair(int32_t left_raw, int32_t right_raw)
    {
        return {settings.left_wheel_direction * left.direction * left_raw,
                settings.right_wheel_direction * right.direction * right_raw};
    }

    void IRAM_ATTR set_target(int32_t left_mV, int32_t right_mV, bool enabled, int32_t bus_mV)
    {
        commands.publish({sys_time::get_us_tick(), enabled ? mode::voltage : mode::disabled,
                          {},{},{left_mV,right_mV},bus_mV,std::min(ceiling,linear_limit_mV(bus_mV))});
    }

    void IRAM_ATTR set_velocity(speed_target l, speed_target r, int32_t bus_mV)
    {
        commands.publish({sys_time::get_us_tick(),mode::velocity,l,r,{},bus_mV,
                          std::min(ceiling,linear_limit_mV(bus_mV))});
    }
}
