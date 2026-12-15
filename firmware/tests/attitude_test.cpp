#include "hw/attitude.h"
#include <cassert>
#include <cstdio>

static bool near(float a, float b){return fabsf(a-b)<1e-4f;}

int main()
{
    sensor::imu_data m;
    // 复合倾斜时，机体 Y/Z 角速度需先投影。
    const float p=-.51f, r=.3f;
    const float ax=-sinf(p), ay=sinf(r)*cosf(p), az=cosf(r)*cosf(p);
    m.q.align(ax,ay,az);
    m.rate[1]=.7f*cosf(r)+.4f*ay;
    m.rate[2]=-.7f*sinf(r)+.4f*az;
    m.project();
    assert(near(m.roll,r) && near(m.pitch,p));
    assert(near(m.pitch_rate,.7f) && near(m.yaw_rate,.4f));

    // 以世界竖直轴匀速旋转，抖动采样，跨越正负 pi。
    m.rate[0]=ax; m.rate[1]=ay; m.rate[2]=az;
    for(int i=0;i<2000;++i)
    {
        const auto prev=m.q;
        m.q.update(m.rate,ax,ay,az,i%2?.0015f:.0025f);
        const auto q=m.q;
        assert(near(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z,1.f));
        assert(q.w*prev.w+q.x*prev.x+q.y*prev.y+q.z*prev.z>.999f);
    }
    m.project();
    assert(near(m.q.yaw(),4.f-6.2831853f) && near(m.roll,r) && near(m.pitch,p));
    m={};
    for(int i=0;i<100;++i)m.q.update(m.rate,.6f,0,1,.002f);
    m.project();
    assert(m.pitch<0 && m.pitch>-.01f && m.pitch_rate==0);
    for(int i=0;i<2000;++i)m.q.update(m.rate,0,0,1,.002f);
    m.project();
    assert(near(m.pitch,0));
    puts("quaternion tests passed: compound tilt, gyro projection, yaw wrap, acceleration rejection");
}
