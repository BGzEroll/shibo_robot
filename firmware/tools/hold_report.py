"""实测平衡时段，按主机发令频率分组统计。"""
import numpy as np
import matplotlib.pyplot as plt
from fixed_report import load
from limit_report import table, ROOT, style


def plot():
    style()
    tx = load(ROOT/"指令.csv.gz")
    rows = []
    for p in sorted(ROOT.glob("w*.csv.gz")):
        q = load(p)
        i = np.flatnonzero(q["mode"]==1)
        if len(i)<100:
            continue
        key = p.name.split(".")[0]
        a = np.flatnonzero(tx["trial"]==key)
        host = tx["host_s"][a]
        interval = tx["period_s"][a]
        t = (q["time_us"]-q["time_us"][i[0]])*1e-6
        pos = (q["left_count"]+q["right_count"])*np.pi*26.3/4096
        dt = np.diff(t)
        mode = np.searchsorted(host,q["host_s"],side="right")-1
        for val in np.unique(interval):
            select = (interval[mode[:-1]]==val)&(q["mode"][:-1]==1)&(q["mode"][1:]==1)
            delta = np.diff(q["wheel_late"])[select]
            sent = np.diff(host)[interval[:-1]==val]
            rows.append([key,val*1000,np.median(sent)*1000,dt[select].sum(),delta.sum(),
                         delta.sum()/dt[select].sum(),dt[select].max()*1000])
        fig,axes = plt.subplots(4,1,figsize=(12,8),sharex=True,layout="constrained")
        for x, y, label in [(0,q["pitch_urad"]*1e-6,"俯仰角 (°)"),
                            (1,q["speed_mm_s"],"轮速 (mm/s)"),
                            (2,pos-pos[i[0]],"相对轮程 (mm)"),
                            (3,q["wheel_late"]-q["wheel_late"][i[0]],"累计迟交 (次)")]:
            axes[x].plot(t[i], np.rad2deg(y[i]) if x==0 else y[i],lw=1,label=label)
            axes[x].set_ylabel(label)
            axes[x].fill_between(t[i],0,1,where=interval[mode[i]]<.02,transform=axes[x].get_xaxis_transform(),
                                 alpha=.1,color="teal")
        axes[0].plot(t[i],np.rad2deg(q["equilibrium_mrad"][i]*.001),lw=1,label="估算平衡角")
        axes[1].plot(t[i],q["command_mm_s"][i],lw=.9,label="摇杆指令")
        for ax in axes[:2]:
            ax.legend(ncol=2,loc="upper right")
        axes[-1].set_xlabel("进入平衡后 (s)")
        fig.suptitle(key+(" 人工扶直启动" if key.startswith("wa") else " 后撑独立起身")+" · 底色标出 14 ms 发令段")
        fig.savefig(ROOT/(key+"平衡.png"),dpi=145)
        plt.close(fig)
    table("通信分组.csv","试次 指令间隔ms 实际间隔中位ms 平衡秒 迟交增量 每秒迟交 遥测最大间隔ms",rows)


if __name__=="__main__":
    plot()
