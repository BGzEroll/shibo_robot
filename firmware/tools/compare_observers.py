"""用悬空记录拟合等效电压模型，进行非均匀量化采样闭环仿真。所有预测只用于候选筛选。"""
import csv
import math as m
import argparse
from pathlib import Path
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.linalg import solve_discrete_are
from fit_wheel_ripple import harmonics, ORDERS
from actuator_report import BASE, load

T = 0.0001
QUANTUM = m.tau/4096
FREQ = [5,10,20,40,60,80,100]
# PI kHz、查表 kHz、观测器、时间常数 ms、等效电压扰动反馈、反算
CASES = {'A':(1,1,'LP',.9,0,0),'B':(1,10,'LP',.9,0,0),
         'B2':(1,10,'LP',.6,0,0),'C':(2,10,'AB',.6,0,0),
         'D':(5,10,'AB',.6,0,0),'E':(10,10,'AB',.6,0,0),
         'F':(2,10,'KF',.6,0,0),'G':(2,10,'AB',.6,1,0),
         'H':(2,10,'ABG',.9,0,0),'I':(2,10,'model',.6,0,0),
         'J':(2,10,'AB',.6,0,1),'K':(1,10,'AB',.9,0,0)}


def design(data, side, lag):
    rows=[]
    for key,q in data.items():
        v=gaussian_filter1d(q[side+'_mrad_s']*.001,2)
        a=np.gradient(v)*1000
        angle=q[side+'_count']*QUANTUM
        u=gaussian_filter1d(q[side+'_mV']*.001,2)
        i=np.r_[165:625,715:1180]
        rows.append(np.column_stack([v[i],a[i],np.tanh(v[i]/.7),np.ones(len(i)),
                                     harmonics(angle[i]),u[i-lag]]))
    a=np.vstack(rows)
    return a[:,:-1],a[:,-1]


def identify(train, valid, side):
    best=None
    for lag in range(1,8):
        x,y=design(train,side,lag)
        model=np.linalg.lstsq(x,y,rcond=None)[0]
        rms=np.sqrt(np.mean((x@model-y)**2))
        if best is None or rms<best[0]:best=rms,lag,model
    rms,lag,model=best
    x,y=design(valid,side,lag)
    check=np.sqrt(np.mean((x@model-y)**2))
    return model,lag,rms,check


def gains(dt):
    a=np.array([[1,dt,dt*dt/2],[0,1,dt],[0,0,1]])
    c=np.array([[1.,0,0]])
    b=np.array([[dt**3/6,dt*dt/2,dt]]).T
    p=solve_discrete_are(a.T,c.T,b@b.T*1e10/dt,np.array([[QUANTUM**2/6]]))
    return tuple(p[:,0]/(p[0,0]+QUANTUM**2/6))


def simulate(cfg, model, table, side):
    rate,comp,obs,tau,dob,back=cfg
    tau*=.001
    kv,ka,fr,offset=model[:4]
    force=harmonics(np.arange(2048)*m.pi/2048)@model[4:]
    # 稳态离散 KF 增益按本次采样间隔预计算。ABG 用三重极点配置。
    kf={d:gains(T*d) for d in range(1,13)} if obs=='KF' else {}
    rng=np.random.default_rng(20261214)
    noise=rng.normal(0,.18,60000)
    x=v=u=cmd=integral=base=ripple=disturb=0.
    first=pos=vel=acc=raw=prev=ev=0.
    prior=0
    records=[]
    samples=0
    # 传感器内部平均近似为 1.1 ms 等效延迟，不把寄存器稳定时间直接当延迟。
    history=[0.]*12
    measure=0
    for i in range(55000):
        ms=i//10
        if ms<500:ref=1.
        elif ms<1000:ref=-1.
        elif ms<1500:ref=15.
        elif ms<2000:ref=-15.
        elif ms<2500:ref=0.
        else:ref=8+sum(.85*m.sin(m.tau*f*ms*.001+j*j) for j,f in enumerate(FREQ))
        if i==measure:
            dt=(i-prior)*T if i else 2*T
            raw=round(history[(i+1)%12]/QUANTUM+noise[i])*QUANTUM
            if obs=='LP':
                first+=(raw-prev-first*dt)/(tau+dt)
                vel+=dt/(tau+dt)*(first-vel)
                pos=raw
            else:
                if obs=='model':
                    acc=(u-kv*vel-fr*m.tanh(vel/.7)-ripple)/ka
                pos+=vel*dt+acc*dt*dt/2
                vel+=acc*dt
                e=raw-pos
                p=tau/(dt+tau)
                if obs=='KF':a,b,c=kf[i-prior if i else 2]
                elif obs=='ABG':a,b,c=1-p**3,1.5*(1-p)**2*(1+p)/dt,(1-p)**3/(dt*dt)
                else:a,b,c=1-p*p,(1-p)**2/dt,0.
                pos+=a*e
                vel+=b*e
                acc+=c*e
            prev,prior=raw,i
            samples+=1
            measure+=1+samples%2
            if side=='right' and measure//50!=i//50:measure+=7
        phase=pos+vel*((i-prior+1)*T)
        if i%(10//comp)==0:
            j=(phase if comp==10 else raw)*128/m.pi
            k=m.floor(j)
            ripple=table[k%128]*(1-(j-k))+table[(k+1)%128]*(j-k)
        tick=i%(10//rate)==0
        if tick:
            e=ref-vel
            dt=.001/rate
            if dob:
                residual=u-ripple-kv*vel-fr*m.tanh(vel/.7)-ka*(vel-ev)/dt
                disturb+=dt/(.018+dt)*(max(-.4,min(.4,residual))-disturb)
                ev=vel
            base=.234375*e+.03125*ref+.15625*max(-1,min(1,ref))+integral+.55*disturb
        req=base+ripple
        cmd=max(-3.85,min(3.85,req))
        if tick:
            if back:integral+=dt*(7.63*e+(cmd-req)/.030)
            elif (req-cmd)*e<=0:integral+=dt*7.63*e
            integral=max(-3.85,min(3.85,integral))
        history[i%12]=x
        if i%10==0:records.append((ref,v,vel,cmd,req,integral))
        # 电压响应一阶近似；注入短时等效外扰，不包含车身耦合。
        u+=T/(.00055+T)*(cmd-u)
        dv=(u-kv*v-fr*m.tanh(v/.7)-offset-force[int(x*2048/m.pi)%2048]-
            (.25 if 3300<=ms<3390 else 0))/ka
        x+=v*T+dv*T*T/2
        v+=dv*T
    r,s,w,u,q,integ=np.array(records).T
    gains_out=[]
    t=np.arange(3500,5500)*.001
    for f in FREQ:
        c=np.exp(-1j*m.tau*f*t)
        gains_out.append((s[3500:]@c)/(r[3500:]@c))
    return [np.mean([s[200:500].std(),s[700:1000].std()]),np.std(w[2200:2500]),
            np.mean(abs(s[3300:3450]-r[3300:3450])),np.sum(q[1500:2000]!=u[1500:2000]),
            np.max(abs(s[1550:1800]+15)),np.sqrt(np.mean((s[3500:]-r[3500:])**2)),
            *[y for g in gains_out for y in (abs(g),np.angle(g,deg=True))]]


def main(folder, train_path, check_path):
    train,check=load(train_path),load(check_path)
    import re
    text=(Path(__file__).parents[1]/'main/controller/wheel_ripple.inc').read_text()
    tables=np.array(re.findall(r'-?\d+',text.split('=')[1]),float).reshape(2,128)*.001
    with (folder/'候选仿真.csv').open('w',newline='') as f,(folder/'电压辨识.csv').open('w',newline='') as g:
        result,fit=csv.writer(f,lineterminator="\n"),csv.writer(g,lineterminator="\n")
        result.writerow(['轮','方案','低速σ','零速测速σ','外扰跟踪MAE','换向饱和ms','换向50ms后最大误差','多正弦RMSE',
                         *[f'{h}Hz{q}' for h in FREQ for q in ('增益','相位')]])
        fit.writerow(['轮','相对延迟ms','拟合RMSE','检验RMSE','速度','加速度','摩擦','截距',
                      *[f'{n}阶{k}' for k in ['cos','sin'] for n in ORDERS]])
        for j,s in enumerate(['left','right']):
            model,lag,rms,check_rms=identify(train,check,s)
            fit.writerow([s,lag,rms,check_rms,*model])
            print(s,lag,rms,check_rms,model[:4],flush=True)
            for key,cfg in CASES.items():
                result.writerow([s,key,*simulate(cfg,model,tables[j],s)])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('--train',type=Path,default=BASE)
    p.add_argument('--check',type=Path,default=BASE.with_name(BASE.name.replace('final','repeat')))
    a=p.parse_args()
    main(a.folder,a.train,a.check)
