"""按实转增益重算固定腿五状态反馈，并直接编译真实控制器执行原测试。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import numpy as np
from scipy.linalg import solve_continuous_are
from limit_report import ROOT, table


def feedback(k):
    kp, kv, ki = k/128/.0263, (k+489/64)/128/.0263, (2e6/262144)/.0263
    p, b, h, g, drag = 186, 44.5, .073, 5.2, 2.2
    a = np.array([[0,1,0,0,0],[p,0,b*(drag+kp),0,-b],[g-h*p,0,-h*b*(drag+kp),0,h*b],
                  [0,0,1,0,0],[0,0,-ki,0,0]])
    u = np.array([[0,-b*kv,h*b*kv,0,ki]]).T
    q = np.diag(np.array([.1,1,.25,.05,2.])**-2)
    r = np.array([[1/.095**2]])
    k = -u.T@solve_continuous_are(a,u,q,r)/r
    return k[0],np.linalg.eigvals(a+u@k)


def header(rate, kl, kr):
    k, _ = feedback((kl+kr)/2)
    return f"""#pragma once

// tools/ground_candidate.py 生成。比例分母 128，按两轮平均增益重算固定腿反馈。
namespace wheel
{{
    constexpr unsigned pi_khz = {rate};
    constexpr int left_kp = {kl}, right_kp = {kr};
    constexpr float pitch_gain = {k[0]:.6f}f, rate_gain = {k[1]:.6f}f;
    constexpr float speed_gain = {k[2]:.6f}f, position_gain = {k[3]:.6f}f, integral_gain = {k[4]:.6f}f;
}}
"""


def evaluate(name,rate,kl,kr):
    k, poles = feedback((kl+kr)/2)
    with TemporaryDirectory() as tmp:
        dest = Path(tmp)/"controller"
        dest.mkdir()
        for path in Path("main/controller").glob("*"):
            if not path.is_file():
                continue
            code = path.read_text()
            (dest/path.name).write_text(code)
        (dest/"wheel_gains.h").write_text(header(rate,kl,kr))
        metrics = []
        for test in ["speed_balance_test","handling_test"]:
            binary = Path(tmp)/test
            subprocess.run(["g++","-std=c++17","-O2","-I"+tmp,"-Imain","-Itests/stubs",
                            "tests/"+test+".cpp", dest/"balance.cpp", dest/"wheel_speed.cpp","-o",binary],check=True)
            proc = subprocess.run([binary]+(["--extended"] if test=="handling_test" else []),
                                  capture_output=True,text=True)
            if proc.returncode:
                print(name,test,proc.stderr)
                return [name,rate,kl,kr,*k,max(poles.real),test+"失败"]
            if test=="handling_test":
                vals = np.array([list(map(float,s.split())) for s in proc.stdout.splitlines() if len(s.split())==13 and s[0].isdigit()])
                metrics = [len(vals),np.median(vals[:,5]-vals[:,4]),vals[:,6].max(),vals[:,10].max()]
        return [name,rate,kl,kr,*k,max(poles.real),"通过",*metrics]


if __name__=="__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--select",choices=("base","p2","p5","p10"))
    args = parser.parse_args()
    cases = [("base",2,42,42),("p2",2,45,48),("p5",5,46,49),("p10",10,47,50)]
    if args.select:
        for name, *values in cases:
            if name==args.select:
                Path("main/controller/wheel_gains.h").write_text(header(*values))
    table("落地候选.csv","方案 频率 左 右 倾角 角速度 轮速 位置 积分 最慢极点 结果 工况数 中位前滑mm 最大回退mm 最大倾角度",
          [evaluate(*args) for args in cases])
