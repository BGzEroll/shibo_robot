#include "wheel_speed.h"
#include "esp_attr.h"
#include <algorithm>

namespace wheel
{
    #include "rack_ripple.inc"
    constexpr int32_t integral_scale=2;

    speed_output IRAM_ATTR speed_loop::request(speed_target target, int32_t speed,
                                               uint16_t phase, uint32_t dt)
    {
        // 表覆盖半机械圈（全部为偶次谐波），保留 8 位插值小数。
        const auto &table = rack_mV[static_cast<unsigned>(motor)];
        const unsigned i = (phase >> 8) & 127;
        const int32_t f = phase & 255;
        const int32_t ripple = (table[i] * (256-f) + table[(i+1)&127] * f + 128) >> 8;
        const int32_t kp = motor==side::left ? left_kp : right_kp;
        if(dt)
        {
            error = target.mrad_s - speed;
            const int32_t kv = motor==side::left ? 471 : 507;
            const int32_t friction = motor==side::left ? 24 : 19;
            const int32_t feed = ((kv * target.mrad_s) >> 6) + 217 * target.rad_s2 +
                friction * std::clamp<int32_t>(target.mrad_s, -1000, 1000);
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
        constexpr int32_t ki = integral_scale;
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
