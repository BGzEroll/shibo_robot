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
# 静态驱动函数可能被 GCC 改名为 $isra$0，直接检查最终链接结果。
# IDF 的共享处理函数同时有任务和 ISR 分支，逐项核对驻留位置。
driver=['i2c_master_isr_handler_default','s_i2c_send_command_async','s_i2c_start_end_command',
        's_i2c_read_command','s_i2c_write_command','i2c_hal_master_trans_start',
        'xQueueGenericSendFromISR','xQueueGiveFromISR','xQueueReceiveFromISR']
symbols=dump('-Ct')
# 队列任务路径不是 PWM 的调用者，但其中的临界区会推迟三级中断进入。
for key in re.findall(r'^ +\w+:(\w+) ', (Path(__file__).resolve().parents[1]/'main/timing.lf').read_text(),re.M):
    functions=[line for line in symbols if ' F ' in line and line.endswith(' '+key)]
    if not functions or any('.iram' not in line for line in functions):
        raise SystemExit(f'内核临界区段检查失败 {key} {functions}')
    print(*functions,sep='\n')
for key in keys+driver:
    names=[line for line in symbols if key in line and ' F ' in line]
    if not names or any('.iram' not in line for line in names):
        raise SystemExit(f'IRAM 检查失败 {key} {names}')
    print(*names,sep='\n')
for line in symbols:
    if 'wheel::ripple_mV' in line or 'wheel::rack_mV' in line or 'wheel::velocity_mV' in line:
        assert '.dram' in line
        print(line)
calls=set()
active=False
for line in dump('-Cd'):
    if re.match(r'^[a-f0-9]+ <',line):
        caller=line.split('<',1)[1].rsplit('>',1)[0]
        active=any(key in caller for key in keys)
        indirect=''
    if not active: continue
    if 'l32r' in line and 'a8,' in line:indirect=line.split('(')[-1].strip(')')
    if 'callx8' in line:calls.add((caller,indirect or '手工检查 '+line))
    match=re.search(r'call\d+\s+([a-f0-9]+ <.*>)',line)
    if match:calls.add((caller,match[1]))
for caller,fn in sorted(calls):
    print(caller,'调用',fn)
    if re.match(r'^(400[d-f]|40[1-3])',fn):
        raise SystemExit('调用到 Flash')
