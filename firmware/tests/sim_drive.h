#pragma once
#include "controller/balance.h"
#include <cmath>

// 主机用真实的双轮执行器推进一拍，上一拍分配和积分送回五状态控制器。
struct sim_drive
{
    wheel::dual_drive drive;
    wheel::drive_output u{};

    void reset(){balance::reset(); drive.reset(); u={};}
    balance::output step(float height, float pitch, float rate, float speed, float yaw,
        float dt, const control::balance_command &cmd, float limit, balance::wheel_feedback p={})
    {
        p.voltage=u;
        auto out=balance::step(height,pitch,rate,speed,yaw,dt,cmd,limit,p);
        if(!out.velocity){drive.reset(); u={}; return out;}
        // 车身 1 ms 内保持测量和目标，以各次分配均值推进机械模型。
        // 下一拍控制器仍读取最后一次积分和分配。
        int left=0, right=0;
        for(unsigned i=0; i<wheel::pi_khz; ++i)
        {
            u=drive.step({{out.left_ref},p.left_mrad_s,uint16_t(uint32_t(p.left)<<4)},
                         {{out.right_ref},p.right_mrad_s,uint16_t(uint32_t(p.right)<<4)},
                         lroundf(dt*1e6f/wheel::pi_khz),lroundf(limit*1000));
            left+=u.left.applied_mV;
            right+=u.right.applied_mV;
        }
        out.left_V=left/(1000.f*wheel::pi_khz);
        out.right_V=right/(1000.f*wheel::pi_khz);
        return out;
    }
};
