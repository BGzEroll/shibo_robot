"""按当次 ELF 解码 ESP32 MCPWM 三级中断的被抢占位置。"""
import argparse
from pathlib import Path
import re
import subprocess
from limit_report import table


def decode(elf, logs, output):
    rows = []
    for log in logs:
        group = test = ""
        for line in log.read_text().splitlines():
            if line.startswith("GROUP "):
                group = line.split()[1]
            if re.fullmatch("[a-z]+[0-9]*",line):
                test = line
            m = re.fullmatch(r"EPC ([0-9a-f]{8}) ([0-9a-f]{8}) (\d+) (\d+) (\d+)(?: ([0-9a-f]{8}) ([0-9a-f]{8}))?", line)
            if m:
                pc, ps, t, n, c, caller, parent = m.groups()
                # Xtensa 窗口 ABI，返回地址高两位是寄存器窗口增量。减三指向 call 指令。
                def call(a):
                    return f"{(int(a,16)&0x3fffffff)+0x40000000-3:x}" if a else "0"
                rows.append([log.parent.name if group else log.stem, group, test, pc, ps,
                             int(t)/240, int(n), int(c), int(n)-int(c),call(caller),call(parent)])
    if rows:
        source = subprocess.check_output(["xtensa-esp-elf-addr2line","-C","-f","-e",str(elf),
                                          *[r[k] for r in rows for k in (3,9,10)]], text=True).splitlines()
        it=iter(source)
        for row in rows:
            for j in range(3):
                fn, path=next(it),next(it)
                if j==0 and row[3]=="4000bff0":
                    fn,path="_xtos_set_intlevel+0x14","ESP32 ROM"
                row.extend([fn,path.split("/")[-1]])
    table(output, "记录 配置 段 PC PS 距tick微秒 剩余周期 计算周期 余量周期 调用点 上层地址 函数 位置 调用者 行 上层候选 位置候选", rows)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf",type=Path)
    parser.add_argument("log",nargs="+",type=Path)
    parser.add_argument("--output",default="中断落点.csv")
    args=parser.parse_args()
    decode(args.elf,args.log,args.output)
