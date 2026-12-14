"""统一台架统计。输入为 speed_bench 的原始记录和禁能日志。"""
import argparse
import csv
import re
from pathlib import Path
import numpy as np
from report_speed import load, align_command, TONES

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'measurements' / '2026-12-14-wheel-speed-final.csv.gz'


def harmonic(q, side, hz, multi=False):
    # 在同一组实际时刻同时拟合位置的斜坡和基波，解析求导避免把测速滤波当作车轮响应。
    t = (q['time_us'] - q['time_us'][0]) * 1e-6
    w = 2*np.pi*hz
    cols = [np.cos(w*t), np.sin(w*t), t, np.ones(len(t))]
    # 多频段的其他音调也参与拟合，避免位置斜坡泄漏到低频基波。
    if multi:
        for other in TONES:
            if other != hz:
                phi=2*np.pi*other*t
                cols.extend([np.cos(phi),np.sin(phi)])
    design = np.column_stack(cols)
    y = np.column_stack([q[side+'_ref']/1000, q[side+'_mrad_s']/1000,
                         q[side+'_count']*2*np.pi/4096])
    a, b = np.linalg.lstsq(design[400:1200], y[400:1200], rcond=None)[0][:2]
    ref, est, pos = a-1j*b
    return est/ref, 1j*w*pos/ref


def metrics(paths, output):
    with output.open('w', newline='') as stream:
        writer = csv.writer(stream,lineterminator="\n")
        writer.writerow('记录 试验 轮 目标 上升ms 持续入带ms 超调百分比 均速误差 标准差 计数差分标准差 饱和百分比 出饱和ms 峰值压差mV 双轮误差差RMS 跟踪MAE 测速增益 测速相位 位置增益 位置相位'.split())
        for path in paths:
            data=load(path)
            for name,q in data.items():
                align_command(q)
                t=q['time_us']*.001
                assert np.all(np.diff(t)>0)
                err=lambda s:(q[s+'_mrad_s']-q[s+'_ref'])*.001
                for side in ['left','right']:
                    ref=q[side+'_ref']*.001
                    speed=q[side+'_mrad_s']*.001
                    pos=q[side+'_count']*2*np.pi/4096
                    dv=abs(q[side+'_request_mV']-q[side+'_mV'])
                    row=[path.stem,name,side]
                    if name.startswith("sine") or name=="multi":
                        for f in TONES if name=="multi" else (int(name[4:]),):
                            g,h=harmonic(q,side,f,multi=name=="multi")
                            label=name if name!="multi" else f"multi{f}"
                            writer.writerow([path.stem,label,side]+['']*12+[abs(g),np.angle(g,deg=True),abs(h),np.angle(h,deg=True)])
                        continue
                    edges=np.flatnonzero(np.diff(ref)!=0)+1
                    if name=='ramp':
                        writer.writerow(row+['']*11+[abs(err(side)[100:1100]).mean()])
                        continue
                    for i,j in zip(edges, list(edges[1:])+[len(ref)]):
                        change=ref[i]-ref[i-1]
                        e=(speed[i:j]-ref[i-1])/change
                        hit=lambda p: t[i+np.argmax(e>=p)] if np.any(e>=p) else np.nan
                        def final(bad):
                            last=np.flatnonzero(bad)
                            k=last[-1]+1 if last.size else 0
                            return t[i+k]-t[i] if i+k<j else np.nan
                        k=j-min(300,(j-i)//2)
                        raw=(pos[k+10:j]-pos[k:j-10])*1000/(t[k+10:j]-t[k:j-10])
                        settled=final(abs(err(side)[i:j])>max(.5,abs(change)*.05))
                        if t[j-1]-t[i]-settled<50: settled=np.nan
                        writer.writerow(row+[ref[i],hit(.9)-hit(.1),settled,max(0,e.max()-1)*100,
                            (pos[j-1]-pos[k])*1000/(t[j-1]-t[k])-ref[i],speed[k:j].std(),raw.std(),
                            (dv[i:j]>0).mean()*100,final(dv[i:j]>0),dv[i:j].max(),
                            np.sqrt(np.mean((err('left')[i:j]-err('right')[i:j])**2)),
                            abs(err(side)[i:j]).mean()])


def parse(path):
    lines=path.read_text().splitlines()
    def rows(key):
        return [dict(re.findall(r'(\w+)=(\d+)',s)) for s in lines if s.startswith(key)]
    profiles=rows('PROFILE')
    if not profiles: return
    cpu=rows('CPU ')
    data=[s.split() for s in lines if s.startswith('DATA ')]
    p=profiles[-1]
    _,_,_,n,late,margin,gap,avg,peak,enc,*_=data[-1]
    usage=[100*(1-sum(int(r['idle'+i]) for r in cpu)/sum(int(r['elapsed']) for r in cpu))
           if cpu else np.nan for i in '01']
    def total(key,field):
        return sum(int(r[field]) for r in rows(key)) if rows(key) else ''
    extra=[total('SENSOR',field) for field in ('l','r','imu','retry')]
    extra.extend([total('ADC','frames'),int(rows('ADC')[-1]['overflows']) if rows('ADC') else ''])
    slack=re.findall(r'SLACK cycles=(-?\d+) late=(\d+)',path.read_text())
    extra.extend([int(slack[-1][0])/240,int(slack[-1][1])] if slack else ['',''])
    return [path.stem,int(n),int(late),int(margin),int(gap),
            *[int(k)/240 for k in (avg,p['p99'],p['p999'],peak,p['sync'],p['sync_max'])],
            int(p['missed']),int(p['stale']),int(enc),int(p['heap']),*usage,*extra]


def timing(d):
    results=[r for p in sorted(d.glob('*.log')) if (r:=parse(p))]
    with (d/'时序.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow('记录 次数 迟交 最小余量 最大间隔 均值 P99 P999 最大 同步均值 同步最大 快照回退 过期 右轮最大间隔 最小堆 CPU0非空闲百分比 CPU1非空闲百分比 左样本 右样本 IMU样本 总线重试 ADC帧 ADC累计溢出 周期余量us 周期迟交'.split())
        w.writerows(results)
    return results


def plot(d, paths):
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font=Path.home()/'.local/share/fonts/NotoSansCJKsc-Regular.otf'
    if font.exists(): font_manager.fontManager.addfont(str(font))
    plt.rcParams.update({'font.family':'Noto Sans CJK SC','axes.unicode_minus':False,'axes.grid':True,
                         'grid.alpha':.2,'axes.spines.top':False,'axes.spines.right':False})
    results=timing(d)
    idle={}
    for p in sorted(d.glob('*.csv.gz')):
        data=next(iter(load(p).values()))
        if 'left_dt' in data: idle[p.name.split('.')[0]]=data
    with (d/'静态.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow('记录 左码σ 右码σ 左速σ 右速σ 左平均年龄 右平均年龄 左最大年龄 右最大年龄 母线均值 母线σ IMU包数 IMU间隔中位 IMU年龄P99 陀螺σ 俯仰σ'.split())
        for name,q in idle.items():
            imu=q['imu_age']
            ts=np.unique((q['time_us']-imu)[imu>=0])
            pitch=q['pitch_1e4'].astype('uint16').view('int16')
            w.writerow([name,*[q[s+k].std()/scale for k,scale in [('_count',1),('_mrad_s',1000)]
                               for s in ['left','right']],*[fn(q[s+'_age']) for fn in [np.mean,np.max]
                               for s in ['left','right']],q['bus_mV'].mean(),q['bus_mV'].std(),len(ts),
                               *([np.median(np.diff(ts)),np.percentile(imu,99),q['gyro_1e4'].std()/1e4,
                                  pitch.std()/1e4] if len(ts)>1 else ['']*4)])
    fig,ax=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    labels={'idle0':'SF0','idle1':'SF1','idle2':'SF2','idle3':'SF3','idle3b':'SF3 复测',
            'idle0f':'SF0 阈值1','lpf600':'低通 0.6 ms','ab600':'αβ 0.6 ms','ab900':'αβ 0.9 ms'}
    keys=[k for k in labels if k in idle]
    for j,s in enumerate(['left','right']):
        ax[0,0].bar(np.arange(len(keys))+(j-.5)*.36,[idle[k][s+'_mrad_s'].std()*.001 for k in keys],
                    width=.36,label=['左','右'][j])
    ax[0,0].set(xticks=range(len(keys)),xticklabels=[labels[k] for k in keys],title='禁能静止 · 速度标准差（rad/s）')
    order={'final10':'PI 1k','final2':'PI 2k','final5':'PI 5k','finalfast':'PI 10k','final20':'FOC 20k 无线',
           'repeat120':'优化前长测','opt120':'优化后无线1','opt120b':'优化后无线2','quiet120':'优化后静默'}
    select=[r for k in order for r in results if r[0]==k]
    for index,label in zip([5,6,7,8],['均值','P99','P99.9','最大']):
        ax[0,1].plot([order[r[0]] for r in select],[r[index] for r in select],'.-',label=label)
    ax[0,1].set(title='禁能运行 · FOC 回调耗时（µs）')
    for path in paths:
        data=load(path)
        for q in data.values():align_command(q)
        for s,title in zip(['left','right'],['左','右']):
            freq=sorted(int(n[4:]) for n in data if n.startswith('sine'))
            if not freq:continue
            gains=np.array([harmonic(data['sine'+str(h)],s,h) for h in freq])
            for j,label in enumerate(['测速','位置求导']):
                name=title+label+(' 基线' if path==BASE else ' '+path.name.split('.')[0])
                ax[1,0].plot(freq,20*np.log10(abs(gains[:,j])),'.-',label=name)
                ax[1,1].plot(freq,np.angle(gains[:,j],deg=True),'.-',label=name)
    ax[1,0].axhline(-3,color='grey',ls='--')
    ax[1,0].set(title='悬空实测 · 闭环增益（dB）',xlabel='频率（Hz）')
    ax[1,1].set(title='悬空实测 · 闭环相位（°）',xlabel='频率（Hz）')
    for a in ax.flat:a.legend(fontsize=8,ncol=2)
    for a in ax[0]:a.tick_params(axis='x',labelrotation=40,labelsize=8)
    fig.savefig(d/'执行器实测.png',dpi=150)
    fig,ax=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    base=load(BASE)
    for a,name,title in zip(ax.flat,['slow','fast','ramp','fast'],
                            ['低速正反转','换向及松开','三角轨迹','换向饱和恢复']):
        q=base[name]
        t=(q['time_us']-q['time_us'][0])*.001
        voltage=a is ax[1,1]
        if not voltage:
            a.plot(t,q['left_ref']*.001,'k--',label='目标',lw=1)
        for s,lab in zip(['left','right'],['左','右']):
            if voltage:
                a.plot(t,q[s+'_request_mV']*.001,'--',label=lab+'请求',lw=1)
                a.plot(t,q[s+'_mV']*.001,label=lab+'分配')
            else:
                a.plot(t,q[s+'_mrad_s']*.001,label=lab+'轮',lw=.95)
        if voltage:a.set_xlim(640,705)
        a.set(title=title,xlabel='时间（ms）',ylabel='指令电压（V）' if voltage else '轮速（rad/s）')
        a.legend(fontsize=8,ncol=2)
    fig.suptitle('旧版双轮悬空实测 · 独立验收前的完整轨迹')
    fig.savefig(d/'基线轨迹.png',dpi=150)
    if (d/'候选仿真.csv').exists():
        with (d/'候选仿真.csv').open() as f: rows=list(csv.reader(f))[1:]
        n=len(rows)//2
        vals=np.array([r[2:] for r in rows],float).reshape(2,n,-1).mean(axis=0)
        fig,ax=plt.subplots(2,2,figsize=(12,7),layout='constrained')
        for a,k,title in zip(ax.flat,[1,4,5,13],['零速测速标准差（rad/s）','换向 50 ms 后峰值误差（rad/s）',
                                                 '多正弦跟踪 RMSE（rad/s）','40 Hz 模型轮速相位（°）']):
            a.bar([r[1] for r in rows[:n]],vals[:,k],color=['#216869' if i in (0,1) else '#628bb6' for i in range(n)])
            a.set(title=title)
        fig.suptitle('等效电压模型仿真 · 两轮均值，仅用于筛选')
        fig.savefig(d/'候选仿真.png',dpi=150)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('bench',type=Path,nargs='*')
    a=p.parse_args()
    metrics([BASE,BASE.with_name(BASE.name.replace('final','repeat')),*a.bench],a.folder/'轨迹.csv')
    plot(a.folder,[BASE,*a.bench])
