#include "wheel_speed.h"
#include "esp_attr.h"
#include <algorithm>

namespace wheel
{
    #include "rack_ripple.inc"
#ifdef SHIBO_SPEED_BENCH
    #include "wheel_ripple.inc"
    #include "velocity_ripple.inc"
    static const int16_t (*active_table)[128]=ripple_mV;
    static int32_t proportional=30, integral_scale=2;
    static bool hold_phase;
    static experiment setup{1,{30,30},{2,2},0,0,1,0,90,1,0};
    void bench_tune(experiment profile)
    {
        setup = profile;
        active_table = rack_mV;
        hold_phase = false;
    }
    // 只在台架启动、两轮均禁能时调用。
    void bench_tune(unsigned selection)
    {
        active_table=(selection&1) ? rack_mV : ripple_mV;
        proportional=30+6*((selection>>1)%3);
        integral_scale=selection>=6 && selection<12 ? 3 : 2;
        hold_phase=selection==12;
        for(unsigned i=0; i<2; ++i)
        {
            setup.kp[i]=proportional;
            setup.ki[i]=integral_scale;
        }
    }
#else
    constexpr auto active_table=rack_mV;
    constexpr int32_t integral_scale=2;
#endif

    speed_output IRAM_ATTR speed_loop::request(speed_target target, int32_t speed,
                                               uint16_t phase, uint32_t dt)
    {
#ifdef SHIBO_SPEED_BENCH
        // 台架 A 组只在 PI 拍更新机械角，隔离补偿刷新率的影响。
        if(hold_phase)
        {
            if(dt){pi_phase=phase;}
            phase=pi_phase;
        }
#endif
        // 表覆盖半机械圈（全部为偶次谐波），保留 8 位插值小数。
        const auto &table = active_table[static_cast<unsigned>(motor)];
        const unsigned i = (phase >> 8) & 127;
        const int32_t f = phase & 255;
        int32_t ripple = (table[i] * (256-f) + table[(i+1)&127] * f + 128) >> 8;
#ifdef SHIBO_SPEED_BENCH
        const unsigned side_index = static_cast<unsigned>(motor);
        const int32_t kp = setup.kp[side_index];
        if(!setup.ripple){ripple = 0;}
        if(setup.ripple>=2)
        {
            const auto &map=velocity_mV[side_index];
            const auto lookup=[&](const int16_t *p) {
                return (p[i]*(256-f)+p[(i+1)&127]*f+128)>>8;
            };
            ripple = lookup(map[0]);
            if(setup.ripple==3)
            {
                ripple += lookup(map[1])*std::clamp<int32_t>(speed,-15000,15000)/15000;
            }
        }
#else
        const int32_t kp = motor==side::left ? left_kp : right_kp;
#endif
        if(dt)
        {
            error = target.mrad_s - speed;
#ifndef SHIBO_SPEED_BENCH
            const int32_t kv = motor==side::left ? 471 : 507;
            const int32_t friction = motor==side::left ? 24 : 19;
            const int32_t feed = ((kv * target.mrad_s) >> 6) + 217 * target.rad_s2 +
                friction * std::clamp<int32_t>(target.mrad_s, -1000, 1000);
#else
            int32_t feed = 4*target.mrad_s + 224*target.rad_s2 +
                20*std::clamp<int32_t>(target.mrad_s, -1000, 1000);
            // 辨识值和半量速度前馈，低速用线性过渡，避免零点阶跃。
            if(setup.feed)
            {
                const int32_t kv = side_index ? 507 : 471; // Q13
                const int32_t friction = side_index ? 19 : 24;
                const int32_t blend = setup.feed == 3 ? 500 : 1000;
                feed = (kv * target.mrad_s >> (setup.feed == 1 ? 7 : 6)) +
                    217*target.rad_s2 + friction*(1000/blend)*std::clamp(target.mrad_s,-blend,blend);
            }
            if(setup.disturbance)
            {
                const int32_t viscous = (side_index ? 62 : 57)*speed/1000;
                const int32_t friction = (side_index ? 146 : 190)*std::clamp<int32_t>(speed,-1000,1000)/1000;
                const int32_t inertial = (speed-last_speed)*1690/int32_t(dt);
                const int32_t residual = last_drive - viscous - friction - inertial;
                load_mV = std::clamp<int32_t>(load_mV + (residual-load_mV)*int32_t(dt)/(setup.disturbance*1000+int32_t(dt)),-350,350);
                last_speed = speed;
                feed += load_mV * 128;
            }
#endif
            base = (kp*error + feed + (integral_q17 >> 10) + 64) >> 7;
        }
        return {base+ripple, base+ripple, integral_q17 >> 17, ripple};
    }

    void IRAM_ATTR speed_loop::commit(speed_output &out, uint32_t dt, int32_t limit)
    {
        if(!dt){return;}
        // 针对最终分配值条件积分。计算用 64 位，避免换向时有符号加法溢出。
        const int32_t residual = out.requested_mV - out.applied_mV;
        const int32_t bound = std::min<int32_t>(limit, 16383) << 17;
        int64_t next = integral_q17;
#ifdef SHIBO_SPEED_BENCH
        const int32_t ki = setup.ki[static_cast<unsigned>(motor)];
        last_drive = out.applied_mV - out.ripple_mV;
        if(setup.backcalc)
        {
            next += int64_t(error)*dt*ki/2 - int64_t(residual)*dt*131072/(setup.backcalc*1000);
        }
        else
#else
        constexpr int32_t ki = integral_scale;
#endif
        if(!residual || (residual > 0 ? error < 0 : error > 0)){next += int64_t(error)*dt*ki/2;}
        integral_q17 = std::clamp<int64_t>(next, -bound, bound);
        out.integral_mV = (integral_q17 + int64_t(65536)) >> 17;
    }

    drive_output IRAM_ATTR dual_drive::step(axis l, axis r, uint32_t dt, int32_t limit)
    {
        auto a = left.request(l.target, l.speed, l.phase, dt);
        auto b = right.request(r.target, r.speed, r.phase, dt);
        const auto x = a.requested_mV, y = b.requested_mV;
        if(x > limit || x < -limit || y > limit || y < -limit)
        {
            // 共模优先，最多为差动预留 400 mV，保持偏航阻尼。
            const int32_t diff = std::clamp((y-x)/2, -limit, limit);
            const int32_t room = limit - std::min<int32_t>(diff < 0 ? -diff : diff, 400);
            const int32_t avg = std::clamp((x+y)/2, -room, room);
            a.applied_mV = std::clamp(avg-diff, -limit, limit);
            b.applied_mV = std::clamp(avg+diff, -limit, limit);
        }
        if(dt)
        {
            left.commit(a,dt,limit);
            right.commit(b,dt,limit);
        }
        return {a,b};
    }

    speed_output speed_loop::step(speed_target target, int32_t measured, int32_t count,
                                  uint32_t dt, int32_t limit)
    {
        auto out = request(target, measured, uint32_t(count)<<4, dt);
        out.applied_mV = std::clamp(out.requested_mV, -limit, limit);
        commit(out, dt, limit);
        return out;
    }
}
