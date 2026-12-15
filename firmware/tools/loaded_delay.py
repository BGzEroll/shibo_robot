"""从地面试车的时间对齐关系估计有效力臂和姿态相对滞后，独立记录检验。"""
import numpy as np
from scipy.integrate import cumulative_trapezoid
from loaded_fit import HAND, VAL, load
from limit_report import table, ROOT


def windows(p, width):
    q = load(p)
    t = q["time_us"]*.000001
    ok = (q["mode"]==1) & (q["left_mV"]==q["requested_left_mV"]) & (q["right_mV"]==q["requested_right_mV"])
    # 每个窗后留三个 10 ms 样本，以便比较至 25 ms 的相对滞后。
    good = ok & (abs(np.diff(t, prepend=0)-.01)<.001)
    i = np.flatnonzero(np.convolve(good.astype(int), np.ones(width+4), "valid")==width+4)
    v = q["speed_mm_s"]*.001
    j = i+width
    rate = q["pitch_rate_mrad_s"]*.001
    theta = q["pitch_urad"]*1e-6
    pitch = cumulative_trapezoid(theta,t,initial=0)
    eq = cumulative_trapezoid(q["equilibrium_mrad"]*.001,t,initial=0)
    target = q["target_mm_s"]*.001
    # 排除长时间近静止的量化抖动。该式只拟合物理相容关系，不是在线预测。
    active = (abs(target[i])>.04) | (abs(rate[i])>.10) | (abs(v[i])>.04)
    i, j = i[active], j[active]
    def shifted(ms,corrected=False):
        a, b = t[i]+ms*.001, t[j]+ms*.001
        dr = np.interp(b,t,rate)-np.interp(a,t,rate)
        grav = np.interp(b,t,pitch)-np.interp(a,t,pitch)
        if corrected:
            grav -= eq[j]-eq[i]
        return np.column_stack([-dr, grav, b-a, v[j]-v[i]])
    return shifted


def run():
    rows = []
    for n in [2,5,10]:
        train = [windows(HAND/(k+".csv.gz"),n) for k in ["初版","早接管","早接管复测"]]
        held = [HAND/"重建.csv.gz",VAL/"vA.csv.gz"]+sorted(ROOT.glob("w*.csv.gz"))
        def fit(ms,corrected):
            x = np.vstack([fn(ms,corrected) for fn in train])
            beta = np.linalg.lstsq(x[:,:3],x[:,3],rcond=None)[0]
            return np.std(x[:,:3]@beta-x[:,3]),ms,beta
        err,lag,beta = min(fit(ms,False) for ms in np.arange(0,25.1,.25))
        _,adj,angle = min(fit(ms,True) for ms in np.arange(0,25.1,.25))
        for p in held:
            test = windows(p,n)
            if not len(test(0)):
                continue
            for label,ms,params in [("原参数",12,[.073,5.2,0]),("新拟合",lag,beta),("原平衡角",12,[.073,5.2,0]),("校正拟合",adj,angle)]:
                x = test(ms,label in ("原平衡角","校正拟合"))
                residual = x[:,:3]@params-x[:,3]
                rows.append([p.name.split(".")[0],n*10,label,ms,*params,len(x),
                             np.sqrt(np.mean(residual**2))*1000,np.std(x[:,3])*1000])
    table("相对滞后.csv","试次 窗长ms 模型 滞后ms 等效力臂m 重力系数 截距 样本 残差mm每秒 轮速增量σ", rows)


if __name__=="__main__":
    run()
