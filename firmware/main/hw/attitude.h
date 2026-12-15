#pragma once
#include <cstdint>
#include <algorithm>
#include <cmath>

namespace sensor
{
    // 右手系，x 向前，y 向左，z 向上。Hamilton 四元数将机体系旋到初始航向的水平系。
    struct quaternion
    {
        float w=1, x=0, y=0, z=0;

        float yaw() const
        {
            return atan2f(2*(w*z+x*y), 1-2*(y*y+z*z));
        }

        void align(float ax, float ay, float az)
        {
            const float r=.5f*atan2f(ay,az);
            const float p=.5f*atan2f(-ax,sqrtf(ay*ay+az*az));
            *this={cosf(r)*cosf(p), sinf(r)*cosf(p), cosf(r)*sinf(p), -sinf(r)*sinf(p)};
        }

        // 加速度计静止时测到的是竖直向上的比力。残差越大，越少跟随运动加速度。
        void update(const float rate[3], float ax, float ay, float az, float dt)
        {
            const float gx=2*(x*z-w*y), gy=2*(w*x+y*z), gz=1-2*(x*x+y*y);
            const float dx=ax-gx, dy=ay-gy, dz=az-gz;
            const float k=1.6f/(1+60*(dx*dx+dy*dy+dz*dz));
            const float a=.5f*dt*(rate[0]+k*(ay*gz-az*gy));
            const float b=.5f*dt*(rate[1]+k*(az*gx-ax*gz));
            const float c=.5f*dt*(rate[2]+k*(ax*gy-ay*gx));
            const float nw=w-x*a-y*b-z*c, nx=x+w*a+y*c-z*b;
            const float ny=y+w*b+z*a-x*c, nz=z+w*c+x*b-y*a;
            const float inv=1/sqrtf(nw*nw+nx*nx+ny*ny+nz*nz);
            *this={nw*inv,nx*inv,ny*inv,nz*inv};
        }
    };

    struct imu_data
    {
        uint64_t timestamp_us = 0; // 事务完成，供时效检查
        quaternion q;
        float rate[3] = {}; // 去偏机体系实测 rad/s，不含姿态校正项
        float roll=0, pitch=0, pitch_rate=0, yaw_rate=0;

        // 每个新 IMU 样本只投影一次。ZYX 欧拉角与对应的物理变化率。
        void project()
        {
            const float gy=2*(q.w*q.x+q.y*q.z), gz=1-2*(q.x*q.x+q.y*q.y);
            roll=atan2f(gy,gz);
            pitch=asinf(std::clamp(2*(q.w*q.y-q.x*q.z),-1.f,1.f));
            const float cos2=gy*gy+gz*gz;
            if(cos2<1e-6f){pitch_rate=yaw_rate=0; return;}
            pitch_rate=(gz*rate[1]-gy*rate[2])/sqrtf(cos2);
            yaw_rate=(gy*rate[1]+gz*rate[2])/cos2;
        }
    };
}
