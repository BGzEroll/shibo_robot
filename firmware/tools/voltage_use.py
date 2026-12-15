"""从每个遥测时刻的实时母线和分配电压复核线性调制范围。"""
import numpy as np
from fixed_report import load
from limit_report import ROOT, table


def rows():
    for path in sorted(ROOT.glob("w*.csv.gz")):
        q = load(path)
        use = (q["flags"]&1)>0
        for side in ["left","right"]:
            v = abs(q[side+"_mV"][use])
            if not len(v):
                continue
            bus = q["bus_mV"][use]
            cap = bus*18919//32768
            ratio = v/cap
            i = np.argmax(ratio)
            yield [path.name.split(".")[0], side, len(v), bus[i], cap[i], v[i], v.max(),
                   ratio[i]*100,(ratio>=.99).sum()]


if __name__=="__main__":
    table("电压利用.csv", "记录 轮 样本 最高利用时母线mV 线性上限mV 分配mV 最大绝对分配mV 利用百分比 达99百分比样本",rows())
