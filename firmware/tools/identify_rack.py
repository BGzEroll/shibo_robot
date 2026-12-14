"""用新版台架的两轮训练数据分别搜索相对滞后，生成半机械圈电压表。"""
import argparse
import csv
from pathlib import Path
import numpy as np
from compare_observers import harmonics,identify,load,ORDERS


def combine(paths):
    return {f'{j}-{key}':q for j,path in enumerate(paths) for key,q in load(path).items()}


def fit(train,valid,report,table):
    with report.open('w',newline='') as stream,table.open('w') as f:
        out=csv.writer(stream,lineterminator='\n')
        out.writerow(['轮','相对延迟ms','拟合RMSE','检验RMSE','速度','加速度','摩擦','截距',
                      *[f'{n}阶{k}' for k in ['cos','sin'] for n in ORDERS]])
        print('// identify_rack.py 生成，前向机械角，半圈 128 点，单位 mV。',file=f)
        print('static const DRAM_ATTR int16_t rack_mV[2][128] =\n{',file=f)
        for side in ['left','right']:
            model,lag,rms,check=identify(train,valid,side)
            out.writerow([side,lag,rms,check,*model])
            values=harmonics(np.arange(128)*np.pi/128)@model[4:]
            print('    {',file=f)
            for row in np.rint(values*1000).astype(int).reshape(-1,16):
                print('        '+', '.join(map(str,row))+',',file=f)
            print('    },',file=f)
        print('};',file=f)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--train',type=Path,nargs='+',required=True)
    p.add_argument('--check',type=Path,nargs='+',required=True)
    p.add_argument('--report',type=Path,required=True)
    p.add_argument('--table',type=Path,required=True)
    a=p.parse_args()
    fit(combine(a.train),combine(a.check),a.report,a.table)
