"""在 ESP-IDF 环境中对实际 ELF 检查控制路径段与 Xtensa 直接调用。"""
from pathlib import Path
import argparse
import subprocess
import re

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('elf',type=Path,default=Path('build/esp32.elf'),nargs='?')
p.add_argument('--objdump',default='xtensa-esp32-elf-objdump')
a=p.parse_args()


def dump(args):
    return subprocess.check_output([a.objdump,args,str(a.elf)],text=True).splitlines()


keys=['on_pwm_empty(', 'wheel::(anonymous namespace)::update(bool)', 'sensor::read_encoders(',
      'wheel::normalize_mV(', 'wheel::modulate(', 'wheel::dual_drive::step(',
      'wheel::speed_loop::request(', 'wheel::speed_loop::commit(', 'i2c::done_callback(',
      'battery::(anonymous namespace)::done(', 'battery::(anonymous namespace)::lost(',
      'vTaskGenericNotifyGiveFromISR','sys_time::get_us_tick()']
symbols=dump('-Ct')
for key in keys:
    names=[line for line in symbols if key in line and ' F ' in line]
    if not names or any('.iram' not in line for line in names):
        raise SystemExit(f'IRAM 检查失败 {key} {names}')
    print(*names,sep='\n')
for line in symbols:
    if 'wheel::ripple_mV' in line or 'wheel::rack_mV' in line:
        assert '.dram' in line
        print(line)
calls=set()
active=False
for line in dump('-Cd'):
    if re.match(r'^[a-f0-9]+ <',line):
        active=any(key in line for key in keys)
        indirect=''
    if not active: continue
    if 'l32r' in line and 'a8,' in line:indirect=line.split('(')[-1].strip(')')
    if 'callx8' in line:calls.add(indirect or '手工检查 '+line)
    match=re.search(r'call\d+\s+([a-f0-9]+ <.*>)',line)
    if match:calls.add(match[1])
for fn in sorted(calls):
    print('调用',fn)
    if fn.startswith('400d') or fn.startswith('400e') or fn.startswith('400f'):
        raise SystemExit('调用到 Flash')
