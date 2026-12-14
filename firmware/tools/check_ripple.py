"""用另一轮复位记录检验旧表、重新拟合的周期项和速度相关扩展。"""
import argparse
import csv
import numpy as np
from pathlib import Path
from compare_observers import design
from actuator_report import BASE,load


def predictors(data,side):
    a,u=design(data,side,4)
    v=a[:,0]
    z=a[:,:4]
    h=a[:,4:]
    return u,v,z,h


def apply_table(q,side,table):
    # 行顺序和 design 一致。表在半圈重复。
    i=np.r_[165:625,715:1180]
    count=np.concatenate([r[side+'_count'][i] for r in q.values()])
    return np.interp(count/16,np.arange(128),table,period=128)*.001


def predict(train,check,side,table):
    y,v,z,h=predictors(train,side)
    yt,vt,zt,ht=predictors(check,side)
    a=apply_table(train,side,table)
    b=apply_table(check,side,table)
    def regression(x,test,target=y):
        return test@np.linalg.lstsq(x,target,rcond=None)[0]
    def features(z,h,v):
        return [z,np.c_[z,h],np.c_[z,h,h*np.sign(v[:,None])],
                np.c_[z,h,h*np.sign(v[:,None]),h*v[:,None]]]
    cases=[regression(x,test) for x,test in zip(features(z,h,v),features(zt,ht,vt))]
    cases.insert(1,b+regression(z,zt,y-a))
    for label,mask in [('全部',np.ones_like(vt,bool)),('正转',vt>0),('反转',vt<0),
                       ('低速',abs(vt)<2),('高速',abs(vt)>10)]:
        yield [side,label,len(vt[mask]),*[np.sqrt(np.mean((p[mask]-yt[mask])**2))*1000 for p in cases]]


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('--train',type=Path,default=BASE)
    p.add_argument('--check',type=Path,default=BASE.with_name(BASE.name.replace('final','repeat')))
    args=p.parse_args()
    import re
    text=(Path(__file__).parents[1]/'main/controller/wheel_ripple.inc').read_text()
    tables=np.array(re.findall(r'-?\d+',text.split('=')[1]),float).reshape(2,128)
    with (args.folder/'周期项检验.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow('轮 工况 数量 无周期项 旧查表 固定谐波 方向谐波 方向和速度谐波'.split())
        for side,table in zip(('left','right'),tables):
            w.writerows(predict(load(args.train),load(args.check),side,table))
