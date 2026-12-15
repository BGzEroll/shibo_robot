"""同一组 ADC DMA 的不同滤波时间常数回放。"""
import numpy as np
import matplotlib.pyplot as plt
from report_speed import load
from limit_report import ROOT, style, table


def run():
    style()
    fig, axes = plt.subplots(2,1,figsize=(10,6),layout="constrained")
    rows=[]
    for path in sorted((ROOT/"B10").glob("*.csv.gz")):
        key = path.name.split(".")[0]
        q = load(path)["bus"]
        t = (q["time_us"]-q["time_us"][0])*.001-650
        frame = q["frame_mV"]
        assert np.all(np.diff(q["frames16"])%65536==1)
        effort = (abs(q["left_mV"])+abs(q["right_mV"]))/2
        j = (t>=-30)&(t<65)
        k = (t>=-300)&(t<-50)
        for div in (1,2,4,8):
            voltage = frame.copy()
            for i in range(1,len(t)):
                voltage[i] = voltage[i-1]+(frame[i]-voltage[i-1])/div
            if div==2:
                assert np.max(abs(voltage[20:]-q["bus_mV"][20:]))<1
                voltage=q["bus_mV"]
            # 以同拍原始帧作为对比，不能反映 ADC 自身误差或相电压。
            rows.append([key,div,frame[k].mean(),frame[j].min(),frame[j].max(),
                         voltage[k].std(),voltage[j].min(),max(abs(effort[j]*(frame[j]/voltage[j]-1)))])
            if key=="base":
                axes[0].plot(t[j],voltage[j],label={1:"原始帧",2:"板上 1/2",4:"回放 1/4",8:"回放 1/8"}[div])
        axes[1].plot(t[j],effort[j]/1000,label=key)
    table("母线回放.csv","组别 平滑分母 恒速母线 换向最低 换向最高 恒速σ 调制最低 等效电压峰差mV", rows)
    for ax, title in zip(axes,["母线电压 (mV)","双轮分配电压绝对值均值 (V)"]):
        ax.set(xlabel="距换向 (ms)",ylabel=title)
        ax.legend(ncol=4)
    fig.suptitle("悬空 ±15 rad/s 换向 · 1 kHz 母线帧与指令电压")
    fig.savefig(ROOT/"母线换向.png",dpi=145)


if __name__=="__main__":
    run()
