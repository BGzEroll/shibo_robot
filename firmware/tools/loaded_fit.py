"""按完整试车拆分闭环预测数据。100 Hz 遥测只能辨识等效动态，不外推至换相延迟。"""
import numpy as np
import matplotlib.pyplot as plt
from limit_report import ROOT, style, table
from fixed_report import load

HAND = ROOT.parent / "2026-12-15-handling"
VAL = ROOT.parent / "2026-12-15-validation"
F = ["轮速", "俯仰", "俯仰角速度", "偏航角速度", "轮速目标", "积分", "共模", "差模",
     "轮速摩擦", "轮差", "角速度增量", "共模增量", "差模增量", "常量"]
TARGET = ["轮速", "俯仰角速度", "偏航角速度", "积分"]
MODELS = {"保持": [], "理想轮速一阶": [0, 4, 13], "车身与目标": [0, 1, 2, 3, 4, 13],
          "含轮端电压": [0, 1, 2, 3, 4, 6, 7, 13], "增广": list(range(len(F)))}


def samples(path):
    q = load(path)
    t = q["time_us"]*1e-6
    dt = np.diff(t)
    # 禁止跨丢帧、位置复位、启停拼接。先验只使用当前和过去的值。
    ok = (q["mode"] == 1) & (q["left_mV"] == q["requested_left_mV"]) & (
        q["right_mV"] == q["requested_right_mV"])
    i = np.flatnonzero(ok[1:-1] & ok[:-2] & ok[2:] &
                       (abs(dt[1:]-.01)<.001) & (abs(dt[:-1]-.01)<.001))+1
    v, rate, yaw, target, integral, l, r = [
        q[k]*.001 for k in "speed_mm_s pitch_rate_mrad_s yaw_rate_mrad_s target_mm_s integral_mV left_mV right_mV".split()]
    u, z = (l+r)/2, (r-l)/2
    wheel = (q["right_count"]-q["left_count"])*(.0263*2*np.pi/4096)
    x = np.column_stack([v[i], q["pitch_urad"][i]*1e-6, rate[i], yaw[i], target[i], integral[i],
                         u[i], z[i], np.tanh(v[i]/.04), (wheel[i]-wheel[i-1])/dt[i-1],
                         rate[i]-rate[i-1], u[i]-u[i-1], z[i]-z[i-1], np.ones(len(i))])
    y = np.column_stack([a[i+1]-a[i] for a in (v, rate, yaw, integral)])
    return x, y


def fit():
    trials = [HAND/(key+".csv.gz") for key in ["初版", "早接管", "早接管复测"]]
    check = [HAND/"重建.csv.gz", VAL/"vA.csv.gz"]
    check += [p for p in sorted(ROOT.glob("w*.csv.gz")) if (load(p)["mode"] == 1).sum()>100]
    X, Y = [np.vstack(a) for a in zip(*(samples(p) for p in trials))]
    rows, coef = [], []
    for name, cols in MODELS.items():
        a = np.linalg.lstsq(X[:, cols], Y, rcond=None)[0]
        for j, c in enumerate(cols):
            coef.append([name, F[c], *a[j]])
        for p in check:
            x, y = samples(p)
            d = x[:, cols]@a-y
            for phase, use in [("所有", np.ones(len(x), bool)), ("行驶", abs(x[:, 0])>.08),
                               ("转向", abs(x[:, 3])>.12)]:
                if use.sum() >= 20:
                    rows.append([name, p.stem.split(".")[0], phase, len(X), use.sum(),
                                 *np.sqrt(np.mean(d[use]**2, axis=0))*1000])
    table("带载系数.csv", "模型 输入 "+" ".join(TARGET), coef)
    table("带载留出.csv", "模型 记录 工况 训练点 测试点 轮速mm每秒 俯仰角速度mrad每秒 偏航角速度mrad每秒 积分mV", rows)
    for r in rows:
        if r[2]=="所有":
            print(*r[:2], r[4], np.round(r[5:], 2))


def start():
    paths = [HAND/"早接管复测.csv.gz", HAND/"重建.csv.gz", VAL/"vA.csv.gz", VAL/"vB.csv.gz",
             *sorted(ROOT.glob("w*.csv.gz"))]
    fig, axes = plt.subplots(2, 2, figsize=(11, 6), layout="constrained")
    rows = []
    for p in paths:
        q = load(p)
        on = np.flatnonzero((q["mode"]==0) & (abs(q["left_mV"])>100))
        if not len(on):
            continue
        t = (q["time_us"]-q["time_us"][on[0]])*.001
        dist = (q["left_count"]+q["right_count"])*(np.pi*.0263/4096)
        use = (t>=0) & (t<=400)
        key = p.name.split(".")[0]
        ok = (q["mode"]==1).sum()>100
        for ax, val, label in zip(axes.flat, [q["pitch_urad"]*1e-6, q["pitch_rate_mrad_s"]*.001,
                                             q["speed_mm_s"]*.001, q["body_mm_s"]*.001],
                                  ["俯仰 (rad)", "俯仰角速度 (rad/s)", "轮速 (m/s)", "车身估计速度 (m/s)"]):
            ax.plot(t[use], val[use], "-" if ok else "--", label=key)
            ax.set(xlabel="首个输出样本后 (ms)", ylabel=label)
        rows.append([key, int(ok), (dist[on[0]]-dist[use].min())*1000,
                     q["speed_mm_s"][use].min(), q["body_mm_s"][use].min(),
                     q["pitch_rate_mrad_s"][use].max(), q["bus_mV"][use].min()])
    axes[0, 0].legend(ncol=2, fontsize=8)
    fig.suptitle("地面起身 · 实线为平衡超过一秒的记录")
    fig.savefig(ROOT/"起身对照.png", dpi=150)
    plt.close(fig)
    table("首400毫秒.csv", "试次 平衡超过一秒 后退轮程mm 最低轮速mm每秒 最低估算车速mm每秒 峰值俯仰角速度mrad每秒 最低母线mV", rows)


if __name__=="__main__":
    style()
    fit()
    start()
