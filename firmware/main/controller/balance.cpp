#include "balance.h"
#include "wheel_speed.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>

namespace balance
{
    namespace
    {
        config settings;
        float linear_reference = 0.f;

        // 500 Hz 采样及片内低通相对轮速的对齐时间。
        constexpr unsigned rate_ticks = 4;
        constexpr float rate_delay = rate_ticks * 0.001f;

        struct ground_state
        {
            wheel_feedback origin{};
            bool initialized = false;
            float position_target = 0.0f;
            float heading_error = 0.0f;
            float speed_history[rate_ticks]{};
            unsigned history_index = 0;
            float body_speed = 0.0f;
            float equilibrium = 0.0f;
            float linear_cmd = 0.0f;
            float first_speed = 0.0f, second_speed = 0.0f;
            float last_wheel_yaw = 0.0f;
            float yaw_residual = 0.0f;
        };
        ground_state ground;

        // 固定腿姿的地面模型中，轴速加上 0.073 m × 俯仰角速度近似为车身速度。
        void observe_body(float tilt, float rate, float speed, float dt, wheel_feedback counts)
        {
            auto &g = ground;
            if(!g.initialized)
            {
                g.origin = counts;
                g.body_speed = speed + 0.073f * rate;
                std::fill_n(g.speed_history, rate_ticks, speed);
                g.initialized = true;
            }

            const float past_speed = g.speed_history[g.history_index];
            g.speed_history[g.history_index] = speed;
            g.history_index = (g.history_index + 1) % rate_ticks;
            // v' = 5.2 (倾角 - 平衡角)，把拖线、姿态偏差等慢扰动并入平衡角。
            // 用相位对齐后的车身速度校正两个状态，误差极点均为 -9 rad/s。
            const float body_accel = 5.2f * (tilt - g.equilibrium);
            const float measured_speed = past_speed + 0.073f * rate + rate_delay * body_accel;
            const float innovation = measured_speed - g.body_speed;
            constexpr float pole = 9.0f;
            g.body_speed += dt * (body_accel + 2.0f * pole * innovation);
            g.equilibrium = std::clamp(g.equilibrium - dt * (pole*pole/5.2f) * innovation, -0.21f, 0.21f);
        }

        struct motion_reference { float pitch, rate, wheel_speed; };

        // 由同一条车身速度曲线求倾角、角速度和轮速，保留起步与制动时的反向轮程。
        motion_reference reference_for(float target, float dt)
        {
            auto &g = ground;
            // 同一参考曲线给出车身速度、角度与角速度，避免摇杆阶跃直接产生轮速尖峰。
            constexpr float w=26.f;
            const float first=std::clamp(w*(target-g.first_speed),-1.40f,1.40f);
            const float second=w*(g.first_speed-g.second_speed);
            const float acceleration=w*(g.second_speed-linear_reference);
            const float rate=w*(second-acceleration)/5.2f;
            const float wheel=linear_reference-.073f*rate;
            g.first_speed+=first*dt;
            g.second_speed+=second*dt;
            linear_reference+=acceleration*dt;
            return {acceleration/5.2f,rate,wheel};
        }

        output ground_step(float pitch, float rate, float speed, float yaw_rate, float dt,
            const control::balance_command &command, wheel_feedback counts)
        {
            auto &g = ground;
            const float tilt = pitch - settings.pitch_offset_rad;
            observe_body(tilt, rate, speed, dt, counts);
            const float angle = tilt - (command.linear_feedback ? 1.f : .90f)*g.equilibrium;
            const float target = command.linear_vel;
            // 只平滑映射后的纵向指令，松杆判定仍用原始目标。
            constexpr float tau = 0.030f;
            g.linear_cmd += dt / (tau + dt) * (target - g.linear_cmd);
            const auto ref = reference_for(g.linear_cmd, dt);
            const float metres_per_count = settings.wheel_radius_m * (6.28318530718f / 4096.0f);
            const float left = (counts.left - g.origin.left) * metres_per_count;
            const float right = (counts.right - g.origin.right) * metres_per_count;
            const float distance = (left + right) * 0.5f;
            // 位置误差就是 LQI 的速度误差积分。停车后参考速度自然归零，
            // 不再按多组阈值重复重设位置原点。
            const float pos_limit = settings.linear_integral_limit_m;
            const bool saturated = counts.saturated;
            if(!command.linear_feedback){g.position_target = distance;}
            else if(!saturated || (g.position_target-distance)*ref.wheel_speed < 0)
            {
                g.position_target += dt*ref.wheel_speed;
            }
            const float position_error = std::clamp(g.position_target-distance,-pos_limit,pos_limit);
            g.position_target = distance+position_error;
            // 双输入 LQI 的共模行，位置误差的存储方向与生成脚本相反。
            const float integral = counts.integral_V;
            // 用同一时刻的车身速度估计和实测角速率表达轮缘速度，
            // 避免将约 4 ms 错位的两个高增益状态直接相加。
            const float aligned_speed = g.body_speed - .073f*rate;
            const float common = ref.wheel_speed + wheel::pitch_gain * (angle - ref.pitch) +
                wheel::rate_gain * (rate - ref.rate) + wheel::speed_gain * (aligned_speed - ref.wheel_speed) -
                wheel::position_gain * position_error + wheel::integral_gain * integral;

            // 相对航向由陀螺积分，轮差仅缓慢纠漂。限制两者积累的偏差，
            // 避免单次打滑在恢复接地后继续拉动航向。
            const float wheel_yaw = (right-left)/0.1142f;
            const float dyaw = wheel_yaw-g.last_wheel_yaw;
            g.last_wheel_yaw = wheel_yaw;
            const float gyro = yaw_rate*dt;
            g.yaw_residual = std::clamp(g.yaw_residual + dyaw - gyro, -.08f, .08f);
            const float correction = 2.f*dt*g.yaw_residual;
            g.yaw_residual -= correction;
            const float yaw = command.yaw_rate;
            const float delta = yaw*dt - gyro - correction;
            if(!counts.diff_saturated || g.heading_error*delta<0)
            {
                const float limit = settings.yaw_integral_limit_rad;
                g.heading_error = std::clamp(g.heading_error+delta,-limit,limit);
            }
            const float turn = .0571f*yaw + wheel::yaw_gain*(yaw_rate-yaw)
                - wheel::heading_gain*g.heading_error + wheel::diff_gain*(counts.diff_integral_V-wheel::yaw_integral_ref*yaw);
            const float to_mrad_s = 1000.0f / settings.wheel_radius_m;
            const float forward = std::clamp(common, -0.85f, 0.85f);
            output result{
                int32_t(lroundf((forward-turn)*to_mrad_s)),
                int32_t(lroundf((forward+turn)*to_mrad_s))};
            result.motion = {g.body_speed, g.equilibrium, position_error, linear_reference, integral, target==0.f && fabsf(linear_reference)>.01f};
            return result;
        }

    }

    /**
     * @brief 初始化平衡配置、参考值和积分状态
     *
     * @param[in] next_settings 平衡配置
     */
    void init(const config &next_settings)
    {
        settings = next_settings;
        reset();
    }

    /**
     * @brief 清空线速度与偏航角速度参考值及误差积分
     */
    void reset()
    {
        ground = {};
        linear_reference = 0.f;
    }

    output step(float pitch_rad, float pitch_rate_rad_s, float linear_speed_m_s,
                float yaw_rate_rad_s, float dt_s, const control::balance_command &command,
                wheel_feedback counts)
    {
        if(command.mode == control::balance_mode::OFF)
        {
            reset();
            return {};
        }

        if(command.reset_reference){reset();}

        if(command.mode == control::balance_mode::RECOVER || command.mode == control::balance_mode::PARK)
        {
            // 轮速反馈克服电机拖曳，积分状态用于避免离地预加载。共模与差动均为 m/s。
            const float integral = counts.integral_V;
            float common, turn;
            if(command.mode==control::balance_mode::RECOVER)
            {
                const float pitch=pitch_rad-settings.pitch_offset_rad;
                common=.862f*linear_speed_m_s-.061f*integral+
                    command.recover_blend*command.feedback_scale*(2.124f*pitch+.144f*pitch_rate_rad_s);
                turn=.046f*command.recover_blend*yaw_rate_rad_s;
            }
            else
            {
                const float rear_rate=std::clamp(6.f*(pitch_rad+.46f),.7f,2.1f);
                common=.788f*linear_speed_m_s-.061f*integral+
                    .282f*(pitch_rad-command.park_start_pitch)+.055f*(pitch_rate_rad_s+rear_rate);
                turn=.047f*yaw_rate_rad_s;
            }
            const float scale=1000.f/settings.wheel_radius_m;
            return {
                int32_t(lroundf(scale*(common+turn))),int32_t(lroundf(scale*(common-turn)))};
        }
        return ground_step(pitch_rad,pitch_rate_rad_s,linear_speed_m_s,yaw_rate_rad_s,dt_s,command,counts);
    }
}
