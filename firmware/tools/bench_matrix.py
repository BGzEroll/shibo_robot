"""逐次复位，重做禁能采样和分频实验。要求预先烧录 SHIBO_SPEED_BENCH。"""
from pathlib import Path
import argparse
import subprocess
import sys

IDLE = {'idle0':'--sf 0 --warmup 19','idle1':'--sf 1','idle2':'--sf 2','idle3':'--sf 3',
        'idle3b':'--sf 3','idle0f':'--fth 1','ab900':'--ab','ab600':'--ab --tau 600',
        'lpf600':'--tau 600','raw500':'--imu 500','raw1000':'--imu 1000'}
TIMING = {'final10':'','final1r':'--radio','final2':'--ab --pi 2 --tau 600',
          'final5':'--ab --pi 5 --tau 600','finalfast':'--ab --pi 10 --tau 600',
          'final20':'--foc 20 --pi 10 --radio','m500':'--imu 500','m1000':'--imu 1000'}
STRESS = {'quiet120':'','opt120':'--radio','opt120b':'--radio'}


def run(args):
    import gzip
    args.folder.mkdir(parents=True,exist_ok=True)
    for group in args.groups:
        profiles,flags={'idle':(IDLE,'--idle --tests l'),
                        'timing':(TIMING,'--shadow --stats --tests l f'),
                        'stress':(STRESS,'--stress')}[group]
        for key,options in profiles.items():
            print(key,flush=True)
            path=args.folder/(key+'.csv')
            cmd=[sys.executable,str(Path(__file__).with_name('speed_bench.py')),
                 '--port',args.port,'--output',str(path),*flags.split(),*options.split()]
            with path.with_suffix('.log').open('x') as log:
                subprocess.run(cmd,stdout=log,check=True)
            if group=='idle':
                with gzip.open(str(path)+'.gz','xb') as compressed:
                    compressed.write(path.read_bytes())
            path.unlink()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',required=True)
    parser.add_argument('folder',type=Path)
    parser.add_argument('groups',nargs='+',choices=['idle','timing','stress'])
    run(parser.parse_args())
