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
            m = re.fullmatch(r"EPC ([0-9a-f]{8}) ([0-9a-f]{8}) (\d+) (\d+) (\d+)", line)
            if m:
                pc, ps, t, n, c = m.groups()
                rows.append([log.parent.name if group else log.stem, group, test, pc, ps,
                             int(t)/240, int(n), int(c), int(n)-int(c)])
    if rows:
        source = subprocess.check_output(["xtensa-esp-elf-addr2line","-C","-f","-e",str(elf),
                                          *[r[3] for r in rows]], text=True).splitlines()
        for row, fn, path in zip(rows, source[::2], source[1::2]):
            row.extend([fn, path.split("/")[-1]])
    table(output, "记录 配置 段 PC PS 距tick微秒 剩余周期 计算周期 余量周期 函数 位置", rows)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf",type=Path)
    parser.add_argument("log",nargs="+",type=Path)
    parser.add_argument("--output",default="中断落点.csv")
    args=parser.parse_args()
    decode(args.elf,args.log,args.output)
