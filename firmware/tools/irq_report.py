"""按每次复位的原始累积计数归一化。不能用带挪车的总数冒充起身增量。"""
import re
from collections import defaultdict
import numpy as np
from limit_report import ROOT, table, style
from fixed_report import load
import matplotlib.pyplot as plt


def run():
    rows, groups = [], defaultdict(list)
    for path in sorted(ROOT.glob("w*.log")):
        s = path.read_text()
        image = re.search("ELF file SHA256: +([a-f0-9]+)",s)[1]
        total = re.search(r"pwm_updates=(\d+) late=(\d+)",s)
        cycles = re.search(r"PWM cycles late=(\d+) margin=(-?\d+).*retries=(\d+)",s)
        if not total or not cycles:
            continue
        n, micros = map(int,total.groups())
        late, margin, retries = map(int,cycles.groups())
        trace = re.search(r"EPC (\w+) (\w+) (\w+)",s)
        addr = [trace[1],*[f"{(int(v,16)&0x3fffffff)+0x40000000-3:08x}" for v in trace.groups()[1:]]] if trace else [""]*3
        q = load(path.with_suffix(".csv.gz"))
        if (q["mode"]==1).sum()>100 and not path.stem.startswith("wa"):
            groups[image].append(path.stem)
        rows.append([path.stem,image,n,micros,late,late*1e6/n,margin/240,retries,*addr])
    table("整车中断.csv","试次 ELF 更新 微秒迟交 周期迟交 周期每百万 最差余量us 快照回退 PC 调用点 上级候选",rows)
    style()
    fig,axes=plt.subplots(3,1,figsize=(10,7),layout="constrained",sharex=True)
    for names in groups.values():
        for name in names:
            q=load(ROOT/(name+".csv.gz"))
            t=(q["time_us"]-q["time_us"][np.flatnonzero(q["flags"]&1)[0]])*.000001
            use=(t>=0)&(t<2)
            pos=(q["left_count"]+q["right_count"])*np.pi*26.3/4096
            for ax,v,label in zip(axes,[np.rad2deg(q["pitch_urad"]*1e-6),q["speed_mm_s"],pos-pos[0]],
                                  ["俯仰角 (°)","轮速 (mm/s)","相对轮程 (mm)"]):
                ax.plot(t[use],v[use],label=name,lw=1.5)
                ax.set_ylabel(label)
    axes[0].legend(ncol=4)
    axes[-1].set_xlabel("首次使能后 (s)")
    fig.suptitle("独立复位后从后撑起身 · 成功进入平衡的试次")
    fig.savefig(ROOT/"重复起身.png",dpi=150)


if __name__=="__main__":
    run()
