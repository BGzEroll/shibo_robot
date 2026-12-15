"""用独立上电记录核对周期电压，训练阶段同时搜索相对延迟。"""
import numpy as np
from scipy.ndimage import gaussian_filter1d
from limit_report import table, ROOT, SIDES
from report_speed import load
from fit_wheel_ripple import harmonics, ORDERS

CASES = ["常系数", "分方向", "随速度", "随速度与方向", "扩展谐波"]


def prepare(trials, side):
    blocks = []
    for p in trials:
        for q in load(p).values():
            i = np.r_[165:625, 715:1180]
            theta = q[side+"_count"]*2*np.pi/4096
            vel = gaussian_filter1d(q[side+"_mrad_s"]*.001, 2)
            acc = np.gradient(vel, q["time_us"]*1e-6)
            u = gaussian_filter1d(q[side+"_mV"], 2)
            blocks.append(np.column_stack([theta[i], vel[i], acc[i], *[u[i-k] for k in range(1, 8)]]))
    return np.vstack(blocks)


def design(data, case):
    angle, v, a = data[:, :3].T
    h = harmonics(angle)
    sign = np.tanh(v/.7)
    x = [v, a, sign, np.ones(len(v)), h]
    if "方向" in case:
        x.append(h*sign[:, None])
    if "速度" in case:
        x.append(h*(v[:, None]/15))
    if case == "扩展谐波":
        phase = angle[:, None]*np.setdiff1d(np.arange(1, 51), ORDERS)
        x.extend([np.cos(phase), np.sin(phase)])
    return np.column_stack(x)


def run():
    rows, phases, tables = [], [], []
    for side in SIDES:
        train, valid = [prepare(sorted((ROOT/folder).glob("*.csv.gz")), side) for folder in ("A10", "A20")]
        for case in CASES:
            x, z = design(train, case), design(valid, case)
            coefficients = np.linalg.lstsq(x, train[:, 3:], rcond=None)[0]
            err = np.mean((x@coefficients-train[:, 3:])**2, axis=0)**.5
            lag = np.argmin(err)
            beta = coefficients[:, lag]
            rms = z@beta-valid[:, 3+lag]
            v = valid[:, 1]
            rows.append([side, case, lag+1, err[lag], np.mean(rms**2)**.5,
                         *[np.mean(rms[m]**2)**.5 for m in (v>0, v<0, abs(v)<2, abs(v)>13)]])
            if case=="随速度":
                tables.append(harmonics(np.arange(128)*np.pi/128)@beta[4:].reshape(2,-1).T)
            if case=="随速度与方向":
                for w in (-15, -5, -1, 1, 5, 15):
                    a, b, c = beta[4:].reshape(3, -1)
                    cos, sin = (a+np.tanh(w/.7)*b+w/15*c).reshape(2, -1)
                    for n, p, q in zip(ORDERS, cos, sin):
                        phases.append([side, w, n, np.hypot(p, q), np.rad2deg(np.arctan2(q, p))])
    dst = ROOT.parents[1]/"firmware/main/controller/velocity_ripple.inc"
    with dst.open("w") as f:
        print("// ripple_validation.py 用 A10 生成。依次为静态项与 +15 rad/s 增量，单位 mV。",file=f)
        print("static const DRAM_ATTR int16_t velocity_mV[2][2][128] = {",file=f)
        for pair in tables:
            print("    {",file=f)
            for h in pair.T:
                print("        {",file=f)
                for line in np.rint(h).astype(int).reshape(-1,16):
                    print("            "+", ".join(map(str,line))+",",file=f)
                print("        },",file=f)
            print("    },",file=f)
        print("};",file=f)
    table("谐波留出.csv", "轮 方案 相对延迟ms 训练mV 独立mV 正转mV 反转mV 低速mV 高速mV", rows)
    table("幅相.csv", "轮 角速度rad每秒 机械阶次 幅值mV 滞后度", phases)


if __name__=="__main__":
    run()
