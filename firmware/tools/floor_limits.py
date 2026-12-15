"""以目标使能和接管的车载时间为准，不把未进入平衡的记录计作成功。"""
import numpy as np
from fixed_report import load
from limit_report import ROOT, table


def run():
    trials, sections = [], []
    for path in sorted(ROOT.glob("w*.csv.gz")):
        q = load(path)
        t = (q["time_us"]-q["time_us"][0])*1e-6
        on = np.flatnonzero(q["flags"]&1)
        if not on.size:
            continue
        t -= t[on[0]]
        label = path.name.split(".")[0]
        pos = (q["left_count"]+q["right_count"])*np.pi*26.3/4096
        pos -= pos[0]
        theta = np.rad2deg(q["pitch_urad"]*1e-6)
        active = q["mode"]==1
        idx = np.flatnonzero(active)
        start = t[idx[0]] if idx.size else np.nan
        duration = t[idx[-1]]-start if idx.size else 0
        launch = t<=max(1.5,start)
        stand = active & (t>=start+2) & (q["action"]=="hold")
        cmd = np.flatnonzero(q["action"]=="probe")
        if cmd.size:
            stand &= t<t[cmd[0]]
        a = np.flatnonzero(stand)
        stop = np.flatnonzero(q["mode"]==2)
        trials.append([label,t[on[-1]],start,duration,-min(pos[launch]),
                       q["speed_mm_s"][launch].min(),q["pitch_rate_mrad_s"][launch].max(),
                       theta[launch].max(),theta[-1],q["bus_mV"].min(),
                       q["wheel_late"][-1]-q["wheel_late"][0],np.diff(t).max()*1000,
                       len(stop)>0,*( [t[a[-1]]-t[a[0]],theta[a].std(),q["speed_mm_s"][a].std(),
                                       np.ptp(pos[a])] if len(a)>1 else [np.nan]*4)])
        edge = np.flatnonzero((np.diff(q["linear_axis"])!=0)|(np.diff(q["yaw_axis"])!=0))+1
        for lo, hi in zip(edge,np.r_[edge[1:],len(q)]):
            linear, yaw = q["linear_axis"][lo], q["yaw_axis"][lo]
            if not (linear or yaw):
                continue
            aft = np.flatnonzero((t>=t[hi]) & (t<t[hi]+2) & active) if hi<len(q) else []
            sections.append([label,t[lo],t[hi-1]-t[lo],linear,yaw,pos[hi-1]-pos[lo],
                abs(q["speed_mm_s"][lo:hi]).max(),abs(q["yaw_rate_mrad_s"][lo:hi]).max(),
                pos[aft[-1]]-pos[hi-1] if len(aft) and not q["linear_axis"][hi] else np.nan])
    table("落地.csv","试次 使能末帧s 平衡开始s 平衡时长s 后退轮程mm 最低轮速 峰值俯仰角速度 最高仰角度 "
          "末帧角度 母线最低mV 迟交增量 最大帧间隔ms 后靠模式 起身后静止秒 倾角σ 轮速σ 轮程峰峰mm",trials)
    table("操纵.csv","试次 开始秒 持续秒 纵向 转向 轮程mm 峰速mm每秒 峰值偏航mrad每秒 松杆后两秒净轮程mm",sections)


if __name__=="__main__":
    run()
