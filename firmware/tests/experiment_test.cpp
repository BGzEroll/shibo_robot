#include "hw/bench_observer.h"
#include "controller/wheel_speed.h"
#include <cassert>
#include <cstdio>

int main()
{
    for(unsigned kind=1;kind<=5;kind++)
    {
        sensor::bench_estimator observer;
        for(float speed : {0.f,1.f,15.f,-15.f,0.f})
        {
            float x=0, mean=0, std=0;
            int count=0;
            for(unsigned k=0;k<5000;k++)
            {
                const int us=k%26==0 ? 840 : 143+k%19;
                x+=us*speed*0.001f;
                const int next=lroundf(x/1.5339808f);
                float v=observer.step((kind<<16)|900, next-count, us);
                count=next;
                assert(std::isfinite(v));
                if(k>=1000){mean+=v; std+=(v-speed)*(v-speed);}
            }
            assert(fabsf(mean/4000-speed)<0.25f);
            assert(sqrtf(std/4000)<2);
        }
    }
    for(uint8_t pi : {1,2,5,10})
    {
        wheel::dual_drive drive;
        wheel::experiment cfg{pi,{39,45},{2,3},2,10,1,0,90,1,8};
        wheel::bench_tune(cfg);
        wheel::axis a{{15000,0},0,0}, b{{-15000,0},0,0};
        for(int i=0;i<2000;i++)
        {
            const auto out=drive.step(a,b,i%(10/pi) ? 0 : 1000/pi,4500);
            assert(abs(out.left.applied_mV)<=4500 && abs(out.right.applied_mV)<=4500);
            if(i==1000){std::swap(a,b);}
        }
        drive.reset();
        const auto out=drive.step({},{},1000/pi,4500);
        assert(out.left.integral_mV==0 && out.right.integral_mV==0);
    }
    puts("悬空参数、非等间隔观测器与复位通过");
}
