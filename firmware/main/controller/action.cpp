#include "action.h"

#include "config.h"
#include "leg.h"
#include <algorithm>
#include <cmath>

namespace control::action
{
    namespace
    {
        struct runtime
        {
            mode current_mode = mode::STOP;
            uint8_t phase = 0;
            uint32_t timer_ms = 0;
            uint32_t stable_ms = 0;
            float park_start_pitch = 0;
        } value;

        void enter(mode next){value = {next};}

        balance_command boot(const feedback &measured, uint32_t tick_ms)
        {
            constexpr uint8_t BRAKE=3;
            balance_command command;
            command.mode = balance_mode::RECOVER;
            command.recover_blend = std::min(value.timer_ms / 220.0f, 1.0f);

            // 固定腿离开支撑时轮子已在滚动。姿态回到可控范围就按零速制动，
            // 保持 BOOT 的起身保护，等车身稳定后才接受摇杆指令。
            const float tilt = measured.pitch_rad - config::get().balance.pitch_offset_rad;
            // 起身时一拍能转过约 0.03 rad。仅在离开后撑后看下一拍是否会越过接管点，
            // 防止恢复电压先回落，再由速度环二次加速。保护与锁位仍使用实测量。
            const float next_tilt = tilt + 0.001f*tick_ms*measured.pitch_rate;
            const bool lifting = tilt < 0.0f && tilt > -0.42f && next_tilt > -0.38f &&
                measured.pitch_rate > 2.6f &&
                measured.speed_m_s < -0.15f;
            if(lifting || (fabsf(tilt) < 0.32f && fabsf(measured.speed_m_s) > 0.15f))
            {
                // 确认脱离支撑后才抬腿，只发送一次，避免在制动期间重复叠加。
                if(value.phase != BRAKE){leg::nudge_fixed_pose(90);}
                value.phase = BRAKE;
            }
            if(value.phase == BRAKE)
            {
                command.mode = balance_mode::BALANCE;
                command.linear_feedback = false;
                // 离地、越过直立点与制动期间只跟随轮程。轮速还高就留在制动阶段，
                // 不因跨过某个速度值提前关断。倒伏与失联判断由控制层统一执行。
            }
            const bool stable = fabsf(tilt) < 0.16f && fabsf(measured.pitch_rate) < 1.2f &&
                fabsf(measured.speed_m_s) < 0.16f;
            value.stable_ms = stable ? value.stable_ms + tick_ms : 0;
            if(value.stable_ms >= 140 && value.timer_ms >= 220)
            {
                // 从直立静止启动时不会经过离地阶段。
                if(value.phase != BRAKE){leg::nudge_fixed_pose(90);}
                command.linear_feedback = true;
                command.reset_reference = value.phase != BRAKE;
                enter(mode::BALANCE);
            }
            else if(value.timer_ms >= 2500){return stop().command;}

            return command;
        }

        balance_command park(const feedback &measured)
        {
            balance_command command;
            command.mode = balance_mode::BALANCE;
            // 运动中先给零速，再从当前倾角后靠。
            if(!value.phase)
            {
                if(fabsf(measured.speed_m_s) >= 0.10f){return command;}
                value.phase = 1;
                value.timer_ms = 0;
                value.park_start_pitch = measured.pitch_rad;
            }
            if(measured.pitch_rad <= -0.44f && measured.pitch_rate <= 0){return stop().command;}
            if(value.timer_ms >= 650 && measured.pitch_rad <= -0.20f){return stop().command;}
            if(value.timer_ms >= 650 || measured.pitch_rate > 0.9f)
            {
                enter(mode::BALANCE);
                command.reset_reference = true;
                return command;
            }
            command.mode = balance_mode::PARK;
            command.park_start_pitch = value.park_start_pitch;
            return command;
        }
    }

    void init(){enter(mode::STOP);}

    output stop()
    {
        enter(mode::STOP);
        leg::set_mode(0);
        return {};
    }

    output step(const control_input &input, const feedback &measured, bool battery_low, uint32_t tick_ms)
    {
        if(battery_low || (input.pressed & buttons::START)){return stop();}
        if((input.pressed & buttons::RB) && value.current_mode==mode::BOOT){return stop();}
        value.timer_ms += tick_ms;
        balance_command command;
        switch(value.current_mode)
        {
            case mode::STOP:
                if(input.pressed & buttons::LB)
                {
                    enter(mode::BOOT);
                    leg::nudge_fixed_pose(0);
                }
                break;
            case mode::BOOT:
                command=boot(measured,tick_ms);
                break;
            case mode::SIT:
                command=park(measured);
                break;
            case mode::BALANCE:
                command.mode=balance_mode::BALANCE;
                if(input.pressed & buttons::RB)
                {
                    enter(mode::SIT);
                    break;
                }
                command.linear_vel=input.linear;
                command.yaw_rate=input.yaw;
                command.reset_reference=(input.held & buttons::SELECT) && (input.pressed & buttons::B);
                if(input.pressed & buttons::A){leg::nudge_fixed_pose(0);}
                else if(input.pressed & buttons::UP){leg::nudge_fixed_pose(18);}
                else if(input.pressed & buttons::DOWN){leg::nudge_fixed_pose(-18);}
                break;
        }
        return {command,value.current_mode,value.phase};
    }
}
