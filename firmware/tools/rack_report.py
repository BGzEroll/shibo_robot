"""逐组比较悬空实转。相位从上层发令算起，频响拟合使用实际时间戳。"""
import argparse
import csv
from pathlib import Path
import numpy as np
from actuator_report import harmonic,metrics,BASE,timing
from report_speed import load,align_command,TONES


def runs(path):
    data=load(path)
    for q in data.values():
        assert len(q['time_us'])==1500 and np.all(np.diff(q['time_us'])>0)
        align_command(q)
    return data


def ripple(q,side):
    x=q[side+'_count']*(2*np.pi/4096)
    t=q['time_us']*1e-6
    v=q[side+'_mrad_s']*.001
    diff=(x[10:]-x[:-10])/(t[10:]-t[:-10])
    return np.mean([[v[i:i+300].std(),diff[i:i+290].std(),
                     abs((x[i+299]-x[i])/(t[i+299]-t[i])-q[side+'_ref'][i]*.001)]
                    for i in [350,900]],axis=0)


def band(freq,g):
    mag=np.abs(g)
    # 在 5 Hz 增益的 1/sqrt(2) 处估算首次下降交点。
    db=20*np.log10(mag/mag[0])+10*np.log10(2)
    pairs=np.flatnonzero((db[:-1]>=0)&(db[1:]<0))
    if not pairs.size:return np.nan
    j=pairs[0]
    return np.interp(0,db[j:j+2][::-1],freq[j:j+2][::-1])


def summary(name,data):
    for s in ['left','right']:
        row=[name,s]
        for test in ['slow','step']:
            row.extend(ripple(data[test],s) if test in data else [np.nan]*3)
        if 'multi' in data:
            q=data['multi']
            rms=np.mean((q[s+'_mrad_s'][400:1200]-q[s+'_ref'][400:1200])**2)**.5*.001
            freq=np.array(TONES)
            g,h=np.array([harmonic(q,s,f,multi=True) for f in freq]).T
            row.extend([rms,band(freq,g),band(freq,h)])
            for a,b in zip(g,h): row.extend([abs(a),np.angle(a,deg=True),abs(b),np.angle(b,deg=True)])
        yield row


def report(paths,folder):
    with (folder/'对照.csv').open('w',newline='') as out:
        w=csv.writer(out,lineterminator='\n')
        w.writerow(['记录','轮',*[str(f)+x for f in (1,5) for x in ('测速σ','差分σ','均速偏差')],
                    '多频RMSE','测速带宽Hz','计数带宽Hz',
                    *[str(f)+x for f in TONES for x in ('测速增益','测速相位','计数增益','计数相位')]])
        for path in paths:
            name=path.name.split('.')[0]
            rows=list(summary(name,runs(path)))
            w.writerows(r+['']*(11+4*len(TONES)-len(r)) for r in rows)
            if len(rows[0])>8:
                a=np.mean(np.array([r[2:] for r in rows]),axis=0)
                print(f'{name:11}',*(f'{x:.3f}' for x in a[[0,1,3,4,6,7,8,25,26,27,28]]))


def sweep(data,side):
    freqs=sorted(int(k[4:]) for k in data if k.startswith('sine'))
    g,h=np.array([harmonic(data['sine'+str(f)],side,f) for f in freqs]).T
    return np.array(freqs),g,h


def charts(folder,times):
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font=Path.home()/'.local/share/fonts/NotoSansCJKsc-Regular.otf'
    if font.exists(): font_manager.fontManager.addfont(str(font))
    plt.rcParams.update({'font.family':'Noto Sans CJK SC','axes.unicode_minus':False,
        'axes.grid':True,'grid.alpha':.2,'axes.spines.top':False,'axes.spines.right':False})
    keys=['a1','b1','ab2','ab5','ab10','final','repeat','radio','long']
    values={r[0]:r[1:] for r in times}
    keys=[k for k in keys if k in values]
    fig,ax=plt.subplots(2,1,figsize=(11,6),layout='constrained')
    x=np.arange(len(keys))
    for j,(label,c) in enumerate([('均值','#007d79'),('P99','#d18a16'),
                                  ('P99.9','#a15658'),('最大','#7553ad')]):
        ax[0].bar(x+(j-1.5)*.19,[values[k][j+4] for k in keys],.19,color=c,label=label)
    ax[0].legend(ncol=4)
    ax[0].set(ylabel='FOC 回调 / µs',xticks=x,xticklabels=keys)
    margins=[values[k][-2] for k in keys]
    ax[1].bar(x,margins,color=['#007d79' if y>0 else '#a15658' for y in margins])
    ax[1].axhline(0,color='k',lw=.7)
    ax[1].set(ylabel='最小装载余量 / µs',xticks=x,xticklabels=keys)
    fig.suptitle('ESP32 双轮控制时序   |   负值表示存在周期预算迟交，long 为禁能压力测试')
    fig.savefig(folder/'执行时序.png',dpi=150)
    plt.close(fig)
    series=[('旧版',runs(BASE),'#747d89'),('重构初版',runs(folder/'initial.csv.gz'),'#d18a16'),
            ('优化版',runs(folder/'final.csv.gz'),'#007d79'),('独立复测',runs(folder/'repeat.csv.gz'),'#7553ad')]
    fig,ax=plt.subplots(2,2,figsize=(12,7),layout='constrained',sharex=True)
    with (folder/'单频带宽.csv').open('w',newline='') as stream:
        w=csv.writer(stream,lineterminator='\n')
        w.writerow(['版本','轮','测速带宽Hz','计数带宽Hz','最高测试频率Hz','测速最大增益dB'])
        for label,data,color in series:
            for k,side in enumerate(['left','right']):
                f,g,h=sweep(data,side)
                w.writerow([label,side,band(f,g),band(f,h),f[-1],20*np.log10(max(abs(g)))])
                ax[0,k].plot(f,20*np.log10(abs(g)),'.-',label=label,color=color)
                ax[1,k].plot(f,np.unwrap(np.angle(g))*180/np.pi,'.-',color=color)
                if label=='优化版':
                    ax[0,k].plot(f,20*np.log10(abs(h)),':',color=color,label='优化版位置求导')
                    ax[1,k].plot(f,np.unwrap(np.angle(h))*180/np.pi,':',color=color)
    for k,name in enumerate(['左轮','右轮']):
        ax[0,k].set(title=name,ylabel='幅值 / dB')
        ax[0,k].axhline(-3,c='k',ls=':',lw=.8)
        ax[1,k].set(xlabel='频率 / Hz',ylabel='相位 / °',xticks=[5,10,20,40,60,80,100])
    ax[0,0].legend(ncol=2,fontsize=9)
    fig.suptitle('双轮悬空实测   |   上层发令到速度反馈，8 rad/s 工作点，单频幅值 3 rad/s')
    fig.savefig(folder/'速度频响.png',dpi=150)
    plt.close(fig)

    old,final=series[0][1],series[2][1]
    fig,axes=plt.subplots(3,2,figsize=(13,9),layout='constrained')
    for panel,(test,title,lo,hi) in zip(axes.flat,[
            ('slow','低速正反转',75,1220),('step','中速换向',610,790),
            ('fast','快速换向',630,740),('ramp','三角轨迹',80,1150),
            ('sine40','40 Hz 正弦',800,900),('fast','母线和电压分配',625,730)]):
        q=final[test]
        t=(q['time_us']-q['time_us'][0])*.001
        panel.set(xlim=(lo,hi),title=title,xlabel='时间 / ms',ylabel='轮速 / (rad/s)')
        if panel is axes[2,1]:
            panel.set_ylabel('电压 / V')
            for key,label,color in [('left_request_mV','左轮请求','#d18a16'),('left_mV','左轮分配','#007d79'),
                                    ('bus_mV','母线','#7553ad')]:
                panel.plot(t,q[key]*.001,label=label,c=color)
            panel.legend(ncol=3,fontsize=9)
            continue
        panel.plot(t,q['left_ref']*.001,'k--',lw=1,label='目标')
        if test in old:
            p=old[test]
            panel.plot((p['time_us']-p['time_us'][0])*.001,p['left_mrad_s']*.001,
                       color='#abb3bc',lw=1,label='旧版左轮')
        for side,label,color in [('left','左轮','#007d79'),('right','右轮','#bb6a17')]:
            panel.plot(t,q[side+'_mrad_s']*.001,c=color,lw=1,label=label)
    axes[0,0].legend(fontsize=9,ncol=4)
    fig.suptitle('悬空闭环实测   |   轮速、限幅与供电')
    fig.savefig(folder/'闭环轨迹.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('files',nargs='*',type=Path)
    a=p.parse_args()
    paths=a.files or sorted(a.folder.glob('*.csv.gz'))
    report(paths,a.folder)
    metrics([BASE,*paths],a.folder/'逐段.csv')
    if not a.files:
        charts(a.folder,timing(a.folder))
