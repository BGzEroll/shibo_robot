"""用同一快换向轨迹对照姿态反馈。仅以事务完成和轮端激励为参照。"""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
from report_speed import load
from limit_report import ROOT, table, style


def replay(t, acc, gyro):
    gravity = np.arctan2(-acc[:,0], np.linalg.norm(acc[:,1:],axis=1))
    init = t < t[0]+.075
    gyro = gyro-np.mean(gyro[init],axis=0)
    pitch = np.mean(gravity[init])
    # 二状态角度 / 零偏滤波与三轴重力向量校正。只用本段开始的静止数据初始化。
    x = np.array([pitch,0.])
    P = np.diag([1e-5,2e-5])
    roll = np.arctan2(acc[init,1].mean(),acc[init,2].mean())
    rot = Rotation.from_euler("xyz",[roll,pitch,0])
    bias = np.zeros(3)
    result = []
    for dt, a, w, g in zip(np.diff(t,prepend=t[0]), acc, gyro, gravity):
        norm = np.linalg.norm(a)
        A = np.array([[1,-dt],[0,1]])
        x = A@x+[w[1]*dt,0]
        P = A@P@A.T+np.diag([5e-6,2e-8])*dt
        y = w-bias
        if abs(norm-1)<.05:
            K = P[:,0]/(P[0,0]+.03**2)
            x += K*(g-x[0])
            P -= np.outer(K,P[0])
            e = np.cross(a/norm,rot.inv().apply([0,0,1]))
            bias -= e*.04*dt
            y += 2.8*e
        rot = rot*Rotation.from_rotvec(y*dt)
        result.append([g,x[0],rot.as_euler("xyz")[1]])
    return np.array(result).T


def analyze():
    style()
    rows = []
    fig, axes = plt.subplots(3,1,figsize=(11,8),layout="constrained")
    for folder in sorted(ROOT.glob("IMU*")):
        for path in sorted(folder.glob("*.csv.gz")):
            q = load(path)["imu"]
            us = q["time_us"]-q["time_us"][0]
            complete = us-q["age_us"]
            keep = (q["age_us"]>=0) & (np.diff(complete,prepend=-1e6)>0)
            t = complete[keep]*1e-6
            gyro = np.column_stack([q[k][keep] for k in ("gx_mrad","gy_mrad","gz_mrad")])*.001
            y = gyro[:,1]
            p = q["pitch_1e4"][keep]*.0001
            acc = np.column_stack([q[k][keep] for k in ("ax","ay","az")])/16384
            name = folder.name+" "+path.stem.split(".")[0]
            if np.any(acc):
                raw, kf, mahony = replay(t,acc,gyro)
                for k, a in [("原始倾角",raw),("板上互补",p),("俯仰KF",kf),("三轴Mahony",mahony)]:
                    axes[2].plot(t*1000, np.rad2deg(a-a[t<.08].mean()),label=name+" "+k,lw=1)
            m = (t>.625)&(t<.76)
            still = (t>.01)&(t<.09)
            rate = y-y[still].mean()
            peak = np.argmax(abs(rate[m]))
            axes[0].plot(t[m]*1000-650,rate[m],".-",label=name)
            axes[1].plot(t*1000,np.rad2deg(p-p[still].mean()),label=name)
            rows.append([name,len(t),np.diff(t).max()*1000,np.median(q["age_us"]),
                         q["right_dt"].max(), y[still].mean()*1000,rate[still].std()*1000,
                         t[m][peak]*1000-650,rate[m][peak],np.rad2deg(np.ptp(p)),
                         *([np.rad2deg(np.ptp(a)) for a in (raw,kf,mahony)] if np.any(acc) else [""]*3)])
    for ax,title in zip(axes,["换向附近俯仰角速度 (rad/s)","板上姿态变化 (°)","原始数据回放 (°)"]):
        ax.set(title=title,xlabel="距换向 (ms)" if ax is axes[0] else "距段首 (ms)")
        ax.legend(fontsize=7,ncol=3)
    fig.suptitle("悬空反作用激励 · 时间按读取完成校正，未测绝对传感器延迟")
    fig.savefig(ROOT/"姿态响应.png",dpi=145)
    table("姿态响应.csv","记录 独立样本 采集最长间隔ms 记录时帧龄中位us 右轮间隔最大us 静止均值mrad每秒 "
          "静止σmrad每秒 峰值距指令ms 峰值rad每秒 板上峰峰度 加速度峰峰度 KF峰峰度 Mahony峰峰度",rows)


if __name__=="__main__":
    analyze()
