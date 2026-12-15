#include "action.h"

#include "config.h"
#include "board.h"
#include "hw/aux_servo.h"
#include <algorithm>
#include <cmath>

namespace control::action
{
    namespace
    {
        constexpr float PI = 3.14159265359f;

        struct runtime
        {
            mode current_mode = mode::STOP;
            uint8_t phase = 0;
            uint32_t timer_ms = 0;
            uint32_t stable_ms = 0, braking_ms = 0;
            float braking_speed = 0;

            int8_t jump_linear = 0;
            int8_t jump_turn = 0;
            float target_yaw = 0.0f;
            float park_start_pitch = 0.0f;

            float camera_deg = 90.0f;
        };

        runtime value;

        /**
         * @brief 计算最短方向的偏航角误差
         *
         * @param[in] target 目标角度，单位 rad
         * @param[in] current 当前角度，单位 rad
         *
         * @return 归一化到 ±π 范围的角度误差，单位 rad
         */
        float angle_error(float target, float current)
        {
            return remainderf(target - current, 2.0f * PI);
        }

        /**
         * @brief 清空动作状态并切换模式，保留相机实际目标角度
         *
         * @param[in] next 目标模式
         */
        void enter(mode next)
        {
            const float camera = value.camera_deg;
            value = {};
            value.current_mode = next;
            value.camera_deg = camera;
        }

        /**
         * @brief 设置起身姿态并进入启动等待阶段
         */
        void start()
        {
            enter(mode::BOOT);
            if(!board::drive_servos)
            {
                // 每次起身以两侧各自的静止回读为零点。
                leg::nudge_fixed_pose(0);
                return;
            }
            leg::set_pose(leg::LEG_LEFT_MIN, leg::LEG_RIGHT_MIN, 450, 250);
            leg::set_mode(1);
            leg::reset();
        }

        /**
         * @brief 将按键转换为腿部伸缩和横滚调整方向并更新姿态
         *
         * @param[in] input 速度和按键快照
         * @param[in] roll_rad 横滚角，单位 rad
         * @param[in] reset_pose 是否恢复默认腿高和横滚目标
         * @param[in] tick_ms 动作周期，单位 ms
         */
        void update_leg(const control_input &input, float roll_rad, bool reset_pose,
            uint32_t tick_ms)
        {
            const bool modifier = input.held & buttons::SELECT;
            const int8_t height_direction = modifier ? 0 :
                (input.held & buttons::DOWN ? 1 : 0) - (input.held & buttons::UP ? 1 : 0);
            const int8_t roll_direction = modifier ? 0 :
                (input.held & buttons::RIGHT ? 1 : 0) - (input.held & buttons::LEFT ? 1 : 0);
            leg::update(roll_rad, height_direction, roll_direction, reset_pose, tick_ms);
        }

        /**
         * @brief 执行起身等待与平衡恢复，稳定后进入行驶模式，超时后停止
         *
         * @param[in] input 速度和按键快照
         * @param[in] measured 当前姿态反馈
         * @param[in] tick_ms 动作周期，单位 ms
         *
         * @return 本周期平衡指令
         */
        balance_command boot(const control_input &input, const feedback &measured,
            const leg::package &legs, uint32_t tick_ms)
        {
            enum : uint8_t
            {
                WAIT_LEG,
                RECOVER,
                BRAKE = 3  // 遥测阶段 2 留给离开支撑
            };
            if(board::drive_servos && value.phase == WAIT_LEG)
            {
                const float rad_per_count = 2.0f * PI / 4096.0f;
                const bool at_start_pose =
                    fabsf(legs.left.position_rad - leg::LEG_LEFT_MIN * rad_per_count) <= 20 * rad_per_count &&
                    fabsf(legs.right.position_rad - leg::LEG_RIGHT_MIN * rad_per_count) <= 20 * rad_per_count;
                if(value.timer_ms >= 350 && at_start_pose)
                {
                    value.phase = RECOVER;
                    value.timer_ms = 0;
                }
                else if(value.timer_ms >= 2000){return stop().command;}
                return {};
            }

            balance_command command;
            command.mode = balance_mode::RECOVER;
            command.recover_blend = std::min(value.timer_ms / 220.0f, 1.0f);
            if(board::drive_servos){update_leg(input, measured.roll_angle, false, tick_ms);}

            // 固定腿离开支撑时轮子已在滚动。姿态回到可控范围就按零速制动，
            // 保持 BOOT 的起身保护，等车身稳定后才接受摇杆指令。
            const float tilt = measured.pitch_rad - config::get().balance.pitch_offset_rad;
            // 起身时一拍能转过约 0.03 rad。仅在离开后撑后看下一拍是否会越过接管点，
            // 防止恢复电压先回落，再由速度环二次加速。保护与锁位仍使用实测量。
            const float next_tilt = tilt + 0.001f*tick_ms*measured.pitch_rate;
            const bool lifting = tilt < 0.0f && tilt > -0.42f && next_tilt > -0.38f &&
                measured.pitch_rate > 2.6f &&
                measured.speed_m_s < -0.15f;
            if(!board::drive_servos && (lifting || (fabsf(tilt) < 0.32f && fabsf(measured.speed_m_s) > 0.15f)))
            {
                // 确认脱离支撑后才抬腿，只发送一次，避免在制动期间重复叠加。
                if(value.phase != BRAKE){leg::nudge_fixed_pose(90);}
                value.phase = BRAKE;
            }
            if(value.phase == BRAKE)
            {
                command.mode = balance_mode::BALANCE;
                command.yaw_feedback = true;
                command.linear_feedback = false;
                // 起身时轮速包含车身转动。越过峰值后仍在减速就继续接管，
                // 只有持续高速且一段时间内没有实质减速才退出。
                const float speed = fabsf(measured.speed_m_s);
                if(value.timer_ms < 250 || speed < 0.60f){value.braking_ms = 0;}
                else if(!value.braking_ms || speed < value.braking_speed - 0.04f)
                {
                    value.braking_speed = speed;
                    value.braking_ms = tick_ms;
                }
                else
                {
                    value.braking_ms += tick_ms;
                    if(value.braking_ms >= 100){return stop().command;}
                }
            }
            const bool stable = fabsf(tilt) < 0.16f && fabsf(measured.pitch_rate) < 1.2f &&
                (board::drive_servos || fabsf(measured.speed_m_s) < 0.16f);
            value.stable_ms = stable ? value.stable_ms + tick_ms : 0;
            if(value.stable_ms >= 140 && value.timer_ms >= 220)
            {
                // 从直立静止启动时不会经过离地阶段。
                if(!board::drive_servos && value.phase != BRAKE){leg::nudge_fixed_pose(90);}
                command.linear_feedback = true;
                command.reset_reference = value.phase != BRAKE;
                enter(mode::BALANCE);
            }
            else if(value.timer_ms >= 2500){return stop().command;}

            return command;
        }

        /**
         * @brief 执行坐下、阻尼、中位校准和重新起身
         *
         * @param[in] input 速度和按键快照
         * @param[in] measured 当前姿态反馈
         * @param[in] legs 当前舵机反馈
         * @param[in] battery_low 电池是否低电
         *
         * @return 本周期平衡指令
         */
        balance_command sit(const control_input &input, const feedback &measured,
            const leg::package &legs, bool battery_low)
        {
            enum : uint8_t
            {
                LOWER,
                DAMP,
                SEATED,
                CALIBRATED
            };
            const bool calibration = (input.held & buttons::SELECT) && (input.pressed & buttons::LB);
            if(!calibration && (input.pressed & buttons::LB) && !battery_low && value.phase >= SEATED)
            {
                start();
                return {};
            }
            if(calibration && value.current_mode == mode::SIT)
            {
                enter(mode::MIDDLE_CALIBRATION);
                value.phase = SEATED;
                leg::set_mode(0);
            }

            balance_command command;
            if(value.phase == LOWER)
            {
                command.mode = balance_mode::BALANCE;
                command.yaw_feedback = true;
                const float count_per_rad = 4096.0f / (2.0f * PI);
                if(abs(static_cast<int16_t>(legs.left.position_rad * count_per_rad) - 2048) <= 50 &&
                   abs(static_cast<int16_t>(legs.right.position_rad * count_per_rad) - 2048) <= 50)
                {
                    leg::set_mode(2);
                    value.phase = DAMP;
                    value.timer_ms = 0;
                }
                else if(value.timer_ms >= 2000){return stop().command;}
            }
            if(value.phase == DAMP)
            {
                command.mode = balance_mode::DIRECT;
                command.direct_left_V = 0.77f;
                command.direct_right_V = 0.77f;
                if(fabsf(measured.pitch_rad) >= 0.25f || value.timer_ms >= 1000)
                {
                    value.phase = SEATED;
                    value.timer_ms = 0;
                    command = {};
                }
            }
            if(value.phase == SEATED)
            {
                if((input.held & buttons::LS) || value.timer_ms >= 10000){leg::set_mode(0);}
                if(value.current_mode == mode::MIDDLE_CALIBRATION)
                {
                    leg::set_mode(0);
                    if(value.timer_ms >= 2000)
                    {
                        leg::calibrate_middle();
                        value.phase = CALIBRATED;
                    }
                }
            }

            return command;
        }

        /**
         * @brief 执行跳跃的蓄力、伸展、落地和恢复阶段
         *
         * @param[in] measured 当前姿态反馈
         *
         * @return 本周期平衡指令
         */
        balance_command jump(const feedback &measured)
        {
            enum : uint8_t
            {
                PREPARE,
                PUSH,
                LAND,
                SETTLE
            };
            const config::settings &settings = config::get();
            const int8_t jump_linear = value.jump_linear;
            const int8_t jump_turn = value.jump_turn;
            const float target_yaw = value.target_yaw;
            balance_command command;
            command.mode = balance_mode::BALANCE;
            command.yaw_feedback = jump_turn != 0 || jump_linear != 0;

            const uint32_t push_ms = jump_linear > 0 ? 650 : jump_linear < 0 ? 700 : 200;
            if(value.phase == PREPARE)
            {
                if(jump_linear != 0)
                {
                    const float ramp_ms = jump_linear > 0 ? 160.0f : 240.0f;
                    command.linear_vel = jump_linear * std::min(settings.max_linear_m_s,
                        jump_linear > 0 ? 0.40f : 0.34f) * std::min(value.timer_ms / ramp_ms, 1.0f);
                }

                if(value.timer_ms >= push_ms)
                {
                    leg::set_pose(leg::LEG_LEFT_MAX + 20, leg::LEG_RIGHT_MAX - 20, 0, 0);
                    value.phase = PUSH;
                    value.timer_ms = 0;
                }
            }
            else if(value.phase == PUSH && value.timer_ms >= 130)
            {
                leg::set_pose(leg::LEG_LEFT_CROUCH, leg::LEG_RIGHT_CROUCH, 0, 0);
                value.phase = LAND;
                value.timer_ms = 0;
            }
            else if(value.phase == LAND && value.timer_ms >= 260)
            {
                value.phase = SETTLE;
                value.timer_ms = 0;
            }
            else if(value.phase == SETTLE && value.timer_ms >= 350)
            {
                enter(mode::BALANCE);
                command.reset_reference = true;
            }

            command.linear_feedback = jump_linear != 0 && value.phase == PREPARE;
            if(command.yaw_feedback)
            {
                const float error = angle_error(target_yaw, measured.yaw_angle);
                const float feed = jump_turn == 0 ? 0.0f :
                    value.phase == PREPARE ? 1.2f : value.phase == PUSH ? 6.4f : 0.0f;
                const float kp = jump_turn == 0 ? 3.0f :
                    value.phase == PREPARE ? 1.4f : value.phase == PUSH ? 2.0f : value.phase == LAND ? 0.35f : 0.8f;
                const float limit = jump_turn == 0 ? 1.8f :
                    value.phase == PREPARE ? 1.8f : value.phase == PUSH ? 6.4f : value.phase == LAND ? 0.4f : 0.5f;
                command.yaw_rate = std::clamp(jump_turn * feed + kp * error, -limit, limit);
            }

            return command;
        }

        /**
         * @brief 处理行驶模式中的按键及腿部姿态
         *
         * @param[in] input 速度和按键快照
         * @param[in] measured 当前姿态反馈
         * @param[in] battery_low 电池是否低电
         * @param[in] tick_ms 动作周期，单位 ms
         *
         * @return 本周期平衡指令
         */
        balance_command drive(const control_input &input, const feedback &measured,
            bool battery_low, uint32_t tick_ms)
        {
            const config::settings &settings = config::get();
            const bool modifier = input.held & buttons::SELECT;
            const bool reset_pose = (input.pressed & buttons::LS) &&
                fabsf(input.linear) < settings.max_linear_m_s * 0.05f;
            balance_command command;
            command.mode = balance_mode::BALANCE;
            command.yaw_feedback = true;
            command.linear_vel = input.linear;
            command.yaw_rate = input.yaw;

            command.reset_reference = modifier && (input.pressed & buttons::B);
            if(!board::drive_servos)
            {
                if(input.pressed & buttons::RB)
                {
                    enter(mode::SIT);
                    value.phase = fabsf(measured.speed_m_s) < 0.10f ? 1 : 0;
                    value.park_start_pitch = measured.pitch_rad;
                    command.linear_vel = command.yaw_rate = 0.0f;
                    return command;
                }
                if(input.pressed & buttons::A){leg::nudge_fixed_pose(0);}
                else if(input.pressed & buttons::UP){leg::nudge_fixed_pose(18);}
                else if(input.pressed & buttons::DOWN){leg::nudge_fixed_pose(-18);}
                return command;
            }

            if(!battery_low && !modifier &&
               (input.pressed & (buttons::B | buttons::X | buttons::A | buttons::Y | buttons::RS)))
            {
                enter(mode::JUMP);
                if(input.pressed & buttons::B){value.jump_turn = -1;}
                else if(input.pressed & buttons::X){value.jump_turn = 1;}
                else if(input.pressed & buttons::A){value.jump_linear = -1;}
                else if(input.pressed & buttons::Y){value.jump_linear = 1;}
                value.target_yaw = measured.yaw_angle + value.jump_turn * PI * 0.5f;
                leg::set_pose(leg::LEG_LEFT_CROUCH, leg::LEG_RIGHT_CROUCH, 450, 250);
                command.linear_vel = 0.0f;
                command.yaw_rate = 0.0f;
                command.yaw_feedback = false;
                command.reset_reference = true;
                return command;
            }
            if(battery_low || (!modifier && (input.pressed & buttons::RB)))
            {
                enter(mode::SIT);
                leg::set_pose(leg::LEG_LEFT_MIN, leg::LEG_RIGHT_MIN, 450, 250);
                return command;
            }
            update_leg(input, measured.roll_angle, reset_pose, tick_ms);
            return command;
        }
    }

    /**
     * @brief 初始化私有动作状态，默认保持停止
     */
    void init()
    {
        value = {};
        stop();
        if(board::drive_servos){aux_servo::set_camera(90);}
    }

    /**
     * @brief 清空动作阶段和计时，关闭腿部力矩
     *
     * @return 停止模式及零轮力矩指令
     */
    output stop()
    {
        enter(mode::STOP);
        if(board::drive_servos){leg::reset();}
        leg::set_mode(0);
        return {};
    }

    /**
     * @brief 根据按键和反馈更新动作，统一维护相机目标角度
     *
     * @param[in] input 速度和按键快照
     * @param[in] measured 当前姿态反馈
     * @param[in] legs 当前舵机反馈
     * @param[in] battery_low 电池是否低电
     * @param[in] tick_ms 距上次动作更新的时间，单位 ms
     *
     * @return 本周期平衡指令及动作模式、阶段
     */
    output step(const control_input &input, const feedback &measured,
        const leg::package &legs,
        bool battery_low, uint32_t tick_ms)
    {
        if(input.pressed & buttons::START){return stop();}
        if(!board::drive_servos && battery_low){return stop();}
        if((input.pressed & buttons::RB) && value.current_mode != mode::BALANCE &&
           value.current_mode != mode::SIT && value.current_mode != mode::MIDDLE_CALIBRATION){return stop();}

        value.timer_ms += tick_ms;
        balance_command command;
        switch(value.current_mode)
        {
            case mode::STOP:
                if((input.pressed & buttons::LB) && !battery_low){start();}
                break;
            case mode::BOOT:
                command = boot(input, measured, legs, tick_ms);
                break;
            case mode::SIT:
                if(!board::drive_servos)
                {
                    if(value.phase == 0)
                    {
                        command.mode = balance_mode::BALANCE;
                        command.yaw_feedback = true;
                        if(fabsf(measured.speed_m_s) >= 0.10f){break;}
                        value.phase = 1;
                        value.timer_ms = 0;
                        value.park_start_pitch = measured.pitch_rad;
                    }
                    if(measured.pitch_rad <= -0.44f && measured.pitch_rate <= 0.0f){return stop();}
                    if(value.timer_ms >= 650 && measured.pitch_rad <= -0.20f){return stop();}
                    if(value.timer_ms >= 650 || measured.pitch_rate > 0.9f)
                    {
                        enter(mode::BALANCE);
                        command.mode = balance_mode::BALANCE;
                        command.yaw_feedback = command.reset_reference = true;
                        break;
                    }
                    command.mode = balance_mode::PARK;
                    command.park_start_pitch = value.park_start_pitch;
                    break;
                }
                [[fallthrough]];
            case mode::MIDDLE_CALIBRATION:
                command = sit(input, measured, legs, battery_low);
                break;
            case mode::JUMP:
                command = jump(measured);
                break;
            case mode::BALANCE:
                command = drive(input, measured, battery_low, tick_ms);
                break;
        }

        if(board::drive_servos && (input.held & buttons::SELECT) && (input.held & (buttons::UP | buttons::DOWN)))
        {
            const int8_t direction = (input.held & buttons::UP ? 1 : 0) - (input.held & buttons::DOWN ? 1 : 0);
            value.camera_deg = std::clamp(value.camera_deg + direction * 120.0f * tick_ms * 0.001f,
                0.0f, 180.0f);
            aux_servo::set_camera(static_cast<uint16_t>(value.camera_deg));
        }

        return {command, value.current_mode, value.phase};
    }
}
