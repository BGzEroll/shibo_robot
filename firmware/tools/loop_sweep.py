"""悬空电压模型的小信号筛选。相位裕度仅为模型推算，未在车上开环注入。"""
import argparse
import csv
import itertools
from pathlib import Path
import numpy as np


def evaluate(plant, gains, stress, t=.001):
    b, inertia = plant
    kp, ki, tau = gains
    scale, delay = stress
    f=np.geomspace(.2,400,3500)
    s=2j*np.pi*f
    # 电压一阶近似、机械导纳、ZOH、测量链。假设零负载工作点远离静摩擦区。
    motor=1/((b+s*inertia*scale)*(1+s*.00055))
    zoh=(1-np.exp(-s*t))/(s*t)
    measurement=np.exp(-s*delay)/(1+s*tau)**2
    c=kp+ki*t/(np.exp(s*t)-1)
    loop=c*motor*zoh*measurement
    response=(c+.03125)*motor*zoh/(1+loop)
    mag=abs(response)/abs(response[0])
    def cross(a,level):
        i=np.flatnonzero(a<=level)
        return i[0] if i.size else -1
    k=cross(abs(loop),1.)
    phase=np.unwrap(np.angle(loop))*180/np.pi
    g=cross(phase,-180)
    return (f[k],180+phase[k],-20*np.log10(abs(loop[g])),f[cross(mag,2**-.5)],20*np.log10(max(mag)))


def main(folder, rack):
    with (folder/'电压辨识.csv').open() as f:
        plants=[(float(r['速度']),float(r['加速度'])) for r in csv.DictReader(f)]
    with (folder/'模型裕度.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow('Kp Ki 时间常数ms 标称交越Hz 标称相位裕度 标称增益裕度dB 标称闭环带宽Hz 标称峰值dB 最小相位裕度 最小增益裕度dB 最低闭环带宽Hz 最大峰值dB'.split())
        grid=itertools.product([.18,.234375,.28,.32],[5.,7.63,10.,14.],[.0006,.0009])
        if rack:
            grid=itertools.product([30/128,36/128,42/128],[7.629,11.444],[.0009])
        period=.0005 if rack else .001
        for kp,ki,tau in grid:
            gains=kp,ki,tau
            nominal=np.mean([evaluate(x,gains,(1.,.00135),period) for x in plants],axis=0)
            stress=np.array([evaluate(x,gains,p,period) for x in plants for p in
                             itertools.product([.8,1.,1.4],[.0006,.00135,.0024])])
            w.writerow([kp,ki,tau*1000,*nominal,*np.min(stress[:,1:4],axis=0),max(stress[:,4])])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--rack',action='store_true',help='复算双轮台架的 2 kHz PI 候选')
    args=parser.parse_args()
    main(args.folder,args.rack)
