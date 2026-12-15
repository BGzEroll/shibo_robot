#pragma once
#include "controller/balance.h"
#include <cmath>

// 主机用真实的双轮执行器推进一拍，上一拍分配和积分送回共模和差模控制器。
struct sim_drive
{
    wheel::dual_drive drive;
    wheel::drive_output u{};

    void reset(){balance::reset(); drive.reset(); u={};}
    struct axes { int left=0,right=0,left_mrad_s=0,right_mrad_s=0; };
    struct volts { float left_V,right_V; balance::motion_state motion; };
    volts step(float pitch,float rate,float speed,float yaw,float dt,const control::balance_command &cmd,
               float limit,axes p)
    {
        const auto l=u.left.requested_mV-u.left.applied_mV, r=u.right.requested_mV-u.right.applied_mV;
        if(cmd.mode==control::balance_mode::BALANCE){pitch+=.003f*rate;}
        const auto out=balance::step(pitch,rate,speed,yaw,dt,cmd,
            {p.left,p.right,(u.left.integral_mV+u.right.integral_mV)*.0005f, std::abs(l+r)>1,
             (u.right.integral_mV-u.left.integral_mV)*.0005f, std::abs(r-l)>1});
        if(cmd.mode==control::balance_mode::OFF){drive.reset(); u={}; return {};}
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
        return {left/(1000.f*wheel::pi_khz),right/(1000.f*wheel::pi_khz),out.motion};
    }
};
