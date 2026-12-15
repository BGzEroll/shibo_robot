"""双轮 LQI 各版本对照，所有时间来自实际板端时标。"""
import re

import matplotlib.pyplot as plt
import numpy as np
from lqi_report import ROOT, analyze, style, table


def compare():
    style()
    timing, constant, stops = [], [], []
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), layout="constrained")
    for name in ("r01", "r02", "d01", "f01", "l01", "l02", "s01", "e01", "e02", "e03", "e04", "e05"):
        log = (ROOT / (name + ".log")).read_text()
        micro = re.search(r"pwm_updates=(\d+) late=(\d+)", log)
        cyc = re.search(r"PWM cycles late=(\d+) margin=(-?\d+).*stale=(\d+) pi=(\d+) retries=(\d+)", log)
        bus = re.search(r"I2C l=(\d+) r=(\d+) imu=(\d+) retry=(\d+)", log)
        timing.append([name, *micro.groups(), *cyc.groups(), *bus.groups()])
        _, _, data = analyze(ROOT / (name + ".csv.gz"))
        q, t, x, pitch = data
        linear = q["linear_axis"]
        turns = q["yaw_axis"]
        v = q["speed_mm_s"]
        indices = np.flatnonzero((np.diff(linear)!=0)|(np.diff(turns)!=0))+1
        for a,b in zip(indices,indices[1:]):
            if linear[a]==0 or turns[a]!=0 or t[b]-t[a]<1:continue
            m = (t>t[a]+.45)&(t<t[b]-.08)
            slope = np.polyfit(t[m],x[m],1)[0]
            constant.append([name,linear[a],t[b]-t[a],np.median(q["command_mm_s"][m]),
                             slope, np.mean(v[m]), v[m].std()])
        sit = np.flatnonzero(q["mode"]==2)
        if len(sit):
            lean = sit[q["phase"][sit]==1]
            j = sit[-1]+1
            stops.append([name,v[sit[0]],t[lean[0]]-t[sit[0]] if len(lean) else np.nan,
                          t[j]-t[sit[0]],x[-1]-x[sit[0]],pitch[-1]])
        if name in ("d01","l01","s01","e03","e05"):
            m=(t>=0)&(t<=1.8)
            axes[0].plot(t[m], x[m],label=name)
        if name in ("d01","l01","s01","e03"):
            a=np.flatnonzero(linear==310)[0]
            m=(t>t[a]-.12)&(t<t[a]+2.7)
            if name=="e03":
                axes[1].plot(t[m]-t[a],q["command_mm_s"][m],"--",color="#263746",label="速度指令")
            axes[1].plot(t[m]-t[a],q["body_mm_s"][m],label=name)
        if name in ("e02","s01","e03"):
            a=np.flatnonzero(linear==-260)[0]
            m=(t>t[a]-.1)&(t<t[a]+1.85)
            axes[2].plot(t[m]-t[a], x[m]-x[a], label=name)
    table("定速.csv","试次 纵向 持续秒 目标mm每秒 轮程拟合mm每秒 平均轮速mm每秒 轮速σ",constant)
    table("后靠.csv","试次 接收时轮速mm每秒 制动秒 至禁能秒 后靠净轮程mm 末角度",stops)
    table("时序.csv","试次 更新数 微秒迟交 周期迟交 最小周期余量 过期 PI次数 快照回退 左采样 右采样 IMU采样 I²C重试",timing)
    for ax, label, title in zip(axes,("轮程 (mm)","速度 (mm/s)","轮程 (mm)"),
                                 ("自主起身","连续换向 · 控制器估算车身速度","负向短推与松杆")):
        ax.set(xlabel="相对时间 (秒)",ylabel=label,title=title)
        ax.legend(ncol=5,fontsize=8)
    axes[2].axvline(.55,color="grey",ls=":")
    fig.savefig(ROOT/"整车对照.png",dpi=150)


if __name__=="__main__":
    compare()
