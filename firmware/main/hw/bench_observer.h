#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace sensor
{
    // 台架用，时间为 ms，角度为 mrad。局部坐标随编码器计数移动。
    struct bench_estimator
    {
        float offset = 0, speed = 0, accel = 0;
        float p00 = 1, p01 = 0, p02 = 0, p11 = 1, p12 = 0, p22 = 1;
        uint32_t profile = 0;

        float step(uint32_t config, int delta, unsigned us)
        {
            if(config != profile){*this = {}; profile = config;}
            const unsigned mode = config >> 16;
            const float dt = us*0.001f, d2 = dt*dt*0.5f;
            float tau = (config & 65535)*0.001f;
            if(mode == 4)
            {
                // 低速增加平滑，高速缩短相位延迟。
                tau *= 1.0f - 0.45f*std::clamp((fabsf(speed)-1.0f)/6.f, 0.f, 1.f);
            }
            offset += speed*dt + accel*d2 - delta*1.5339808f;
            speed += accel*dt;
            const float h = dt/(dt+tau);
            float a = h*(2-h), b = h*h/dt, c = 0;
            if(mode == 2)
            {
                // 三重离散极点 1-h。
                a = 1-(1-h)*(1-h)*(1-h);
                b = 1.5f*h*h*(2-h)/dt;
                c = h*h*h/(dt*dt);
            }
            if(mode == 3)
            {
                // 常加速度 KF。白噪声驱动加速度，按实测 dt 传播六个独立协方差。
                const float q = 0.05f/(tau*tau*tau*tau*tau*tau);
                const float u = p00 + 2*dt*p01 + dt*dt*p11 + 2*d2*(p02+dt*p12) + d2*d2*p22;
                const float v = p01 + dt*(p02+p11) + (d2+dt*dt)*p12 + dt*d2*p22;
                const float w = p02 + dt*p12 + d2*p22;
                const float inv = 1/(u+0.40f);
                a = u*inv; b = v*inv; c = w*inv;
                p00 = 0.4f*a; p01 = 0.4f*b; p02 = 0.4f*c;
                p11 += 2*dt*p12 + dt*dt*p22 - b*v;
                p12 += dt*p22 - b*w;
                p22 += q*dt - c*w;
            }
            // 量化区间内少追逐一计数跳变，偏离区间后保持线性校正。
            const float e = mode == 5 ? offset-0.6f*std::clamp(offset,-0.767f,0.767f) : offset;
            speed -= b*e;
            accel -= c*e;
            offset -= a*e;
            return speed;
        }
    };
}
