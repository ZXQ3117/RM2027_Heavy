#!/usr/bin/env python3
"""TASK-023 MC02 四麦轮串级PID/驻车保持主机工具（CMSIS-DAP/OpenOCD 读写 g_mh 邮箱）。
CAN1 ID1 右前/ID2 左前/ID3 左后/ID4 右后。默认失能，所有命令经 SWD 邮箱下发。
常用：
  --status
  --arm / --disarm / --release / --estop / --reset-fault
  --hold [--offset 0.02]          捕获当前位置为目标进入驻车
  --speed-all 30 --seconds 3      四轮统一物理前进 rpm 给定（心跳保持）
  --speed 30 30 30 30 --seconds 3 分别给定四轮物理 rpm
  --param ktheta 8.0 ...          修改参数（ktheta omega_max kpv ki int_limit current_limit deadband_in deadband_out slew hold_offset）
  --interactive                   键盘交互
"""
import argparse, json, os, re, select, socket, struct, subprocess, sys, tempfile, termios, time, tty
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEFAULT_ELF = ROOT / '.pio/build/mecanum_hold/firmware.elf'
MAGIC = 0x4d484c44
WORDS = 126
SIZE = WORDS * 4
STATES = ['DISABLED', 'ARMED', 'SPEED', 'HOLD', 'FAULT']
FAULTS = ['NONE', 'FEEDBACK', 'CONTINUITY', 'TEMP', 'OVERCURRENT', 'ESTOP', 'STALL', 'TORQUE_DIFF', 'DIRECTION', 'INTERNAL']
CMDS = {'none': 0, 'arm': 1, 'disarm': 2, 'speed': 3, 'hold': 4, 'release': 5, 'estop': 6, 'reset_fault': 7, 'set_param': 8, 'legs_hold': 9, 'legs_release': 10, 'legs_lower': 11, 'legs_enable': 12, 'legs_poll': 13}
PARAMS = {'ktheta': 0, 'omega_max': 1, 'kpv': 2, 'ki': 3, 'int_limit': 4, 'current_limit': 5,
          'deadband_in': 6, 'deadband_out': 7, 'slew': 8, 'hold_offset': 9}
FLOAT_FIELDS = ['ktheta', 'omega_max', 'kpv', 'ki', 'int_limit', 'current_limit',
                'deadband_in', 'deadband_out', 'slew_limit', 'hold_offset']

def find_openocd():
    cands = [Path.home()/'.platformio/packages/tool-openocd/bin/openocd',
             Path('/usr/bin/openocd'), Path('/usr/local/bin/openocd')]
    for c in cands:
        if c.is_file(): return c, c.parent.parent/'openocd/scripts'
    from shutil import which
    w = which('openocd')
    if w:
        p = Path(w); return p, p.parent.parent/'openocd/scripts'
    raise FileNotFoundError('openocd not found')

def resolve_dap(serial):
    if not serial or not re.fullmatch(r'[A-Za-z0-9_-]{4,80}', serial):
        raise ValueError('--dap 需至少4位序列号尾号')
    exact, partial = [], []
    for d in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if (d/'idVendor').read_text().strip().lower() != 'faed': continue
            sn = (d/'serial').read_text().strip()
        except OSError: continue
        if sn == serial: exact.append(sn)
        elif sn.lower().endswith(serial.lower()): partial.append(sn)
    if len(exact) == 1: return exact[0]
    if len(partial) == 1: return partial[0]
    raise ValueError(f'DAP 序列号匹配失败 {serial}: exact={exact} partial={partial}')

class Link:
    def __init__(self, elf, dap):
        out = subprocess.check_output(['arm-none-eabi-nm', '-S', str(elf)], text=True)
        self.addr = self.size = None
        for line in out.splitlines():
            p = line.split()
            if len(p) >= 4 and p[3] == 'g_mh':
                self.addr, self.size = int(p[0], 16), int(p[1], 16)
        if self.addr is None: raise RuntimeError('ELF 缺少 g_mh')
        if self.size != SIZE: raise RuntimeError(f'g_mh size {self.size} != {SIZE}')
        self.openocd, self.scripts = find_openocd()
        self.serial = resolve_dap(dap)
        self.proc = self.sock = None
        self.seq = 0
        self.hb = 0
    def __enter__(self):
        s = socket.socket(); s.bind(('127.0.0.1', 0)); port = s.getsockname()[1]; s.close()
        cmd = [str(self.openocd), '-s', str(self.scripts), '-f', 'interface/cmsis-dap.cfg',
               '-c', f'adapter serial {self.serial}', '-c', 'transport select swd',
               '-f', 'target/stm32h7x.cfg', '-c', 'gdb port disabled', '-c', 'tcl port disabled',
               '-c', f'telnet port {port}', '-c', 'init']
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        deadline = time.time() + 5
        while time.time() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError('OpenOCD 启动失败: ' + self.proc.stdout.read()[-800:])
            try:
                self.sock = socket.create_connection(('127.0.0.1', port), timeout=1); break
            except OSError: time.sleep(0.05)
        if not self.sock: raise RuntimeError('OpenOCD telnet 超时')
        self.sock.settimeout(2.0); self._prompt()
        mb = self.read()
        if mb['magic'] != MAGIC:
            self.close(); raise RuntimeError(f'g_mh magic=0x{mb["magic"]:08x}，固件不匹配')
        self.seq = mb['cmd_seq']
        self.hb = mb['hb_seq']
        return self
    def __exit__(self, *a): self.close()
    def _prompt(self):
        data = b''
        while b'> ' not in data and b'\x1a' not in data:
            c = self.sock.recv(4096)
            if not c: break
            data += c
        return data.decode('utf-8', 'replace')
    def cmd(self, text):
        self.sock.sendall((text + '\n').encode())
        out = self._prompt()
        if 'Error' in out: raise RuntimeError(f'OpenOCD 命令失败 {text}: {out.strip()}')
        return out
    def write32(self, idx, value):
        self.cmd(f'mww 0x{self.addr + idx*4:08x} 0x{value & 0xffffffff:08x}')
    def read_words(self, count):
        out = self.cmd(f'mdw 0x{self.addr:08x} {count}')
        vals = []
        for line in out.splitlines():
            m = re.search(r'0x[0-9a-fA-F]+:\s*(.*)', line)
            if m:
                for tok in m.group(1).split():
                    if re.fullmatch(r'[0-9a-fA-F]{8}', tok): vals.append(int(tok, 16))
        if len(vals) < count: raise RuntimeError('mdw 读取邮箱失败')
        return vals[:count]
    def read_word(self, idx):
        return self.read_words(idx + 1)[idx]
    def read(self):
        v = self.read_words(WORDS)
        mb = {'magic': v[0], 'cmd_seq': v[1], 'cmd': v[2], 'arg0': v[3], 'arg1': v[4],
              'arg2': v[5], 'arg3': v[6], 'hb_seq': v[7], 'hb_mode': v[8],
              'hb_rpm': v[9:13], 'cmd_ack_seq': v[13], 'status': v[14], 'state': v[15],
              'fault': v[16], 'fault_detail': v[17],
              'sign': [x - 0x100000000 if x >= 0x80000000 else x for x in v[18:22]],
              'tick_ms': v[96], 'fb_frames': v[97], 'fb_errors': v[98],
              'tx_frames': v[99], 'tx_done': v[100], 'tx_fail': v[101], 'rx_frames': v[102]}
        for i, name in enumerate(FLOAT_FIELDS):
            mb[name] = struct.unpack('<f', struct.pack('<I', v[22 + i]))[0]
        for key, base in (('angle', 32), ('rpm', 36), ('current', 40), ('temp', 44),
                          ('cum_counts', 48), ('out_current', 88), ('age_ms', 92)):
            arr = []
            for k in range(4):
                x = v[base + k]
                if x >= 0x80000000: x -= 0x100000000
                arr.append(x)
            mb[key] = arr
        for key, base in (('theta', 52), ('theta_ref', 56), ('omega_ref', 60), ('rpm_ref', 64),
                          ('e_theta', 68), ('e_rpm', 72), ('integral', 76), ('u_phys', 80),
                          ('raw_cmd', 84)):
            mb[key] = [struct.unpack('<f', struct.pack('<I', v[base + k]))[0] for k in range(4)]
        mb['leg_hold_active'] = v[103]
        for key, base in (('leg_target_raw', 104), ('leg_raw', 106), ('leg_status', 108),
                          ('leg_temp', 110), ('leg_age_ms', 112)):
            arr = []
            for k in range(2):
                x = v[base + k]
                if key != 'leg_age_ms' and x >= 0x80000000: x -= 0x100000000
                arr.append(x)
            mb[key] = arr
        mb['leg_fault'] = v[114]
        mb['leg_kp'] = struct.unpack('<f', struct.pack('<I', v[115]))[0]
        mb['leg_kd'] = struct.unpack('<f', struct.pack('<I', v[116]))[0]
        mb['leg_ramp_rate'] = struct.unpack('<f', struct.pack('<I', v[117]))[0]
        mb['leg_torque_nm'] = [struct.unpack('<f', struct.pack('<I', v[120+k]))[0] for k in range(2)]
        mb['leg_rotor_temp'] = [v[122], v[123]]
        return mb
    def close(self):
        if self.sock:
            try: self.sock.sendall(b'shutdown\n')
            except OSError: pass
            try: self.sock.close()
            except OSError: pass
            self.sock = None
        if self.proc:
            try: self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try: self.proc.wait(timeout=2)
                except subprocess.TimeoutExpired: self.proc.kill()
            self.proc = None
    def send_cmd(self, name, a0=0, a1=0, a2=0, a3=0, timeout=1.0):
        self.seq = (self.seq + 1) & 0xffffffff
        self.write32(3, a0); self.write32(4, a1); self.write32(5, a2); self.write32(6, a3)
        self.write32(2, CMDS[name]); self.write32(1, self.seq)
        t0 = time.time()
        while time.time() - t0 < timeout:
            mb = self.read()
            if mb['cmd_ack_seq'] == self.seq:
                return mb
            time.sleep(0.01)
        raise TimeoutError(f'命令 {name} 未确认')
    def bump_hb(self, mode=0, rpms=None):
        if rpms is not None:
            self.write32(8, 1)
            for k in range(4): self.write32(9 + k, int(rpms[k]))
        self.hb = (self.hb + 1) & 0xffffffff
        self.write32(7, self.hb)

def fbits(v):
    return struct.unpack('<i', struct.pack('<f', float(v)))[0]

def status_text(mb):
    st = STATES[mb['state']] if mb['state'] < len(STATES) else str(mb['state'])
    ft = FAULTS[mb['fault']] if mb['fault'] < len(FAULTS) else str(mb['fault'])
    lines = [f"state={st} fault={ft}({mb['fault_detail']}) params ktheta={mb['ktheta']:.2f} omax={mb['omega_max']:.3f} "
             f"kpv={mb['kpv']:.2f} ki={mb['ki']:.2f} ilim={mb['current_limit']:.0f} intlim={mb['int_limit']:.0f}",
             f"tx={mb['tx_frames']}/{mb['tx_done']} fail={mb['tx_fail']} rx={mb['rx_frames']} fb_err={mb['fb_errors']}"]
    lines.append(f"legs: hold_active={mb['leg_hold_active']} fault={mb['leg_fault']} kp={mb['leg_kp']:.1f} kd={mb['leg_kd']:.2f} ramp={mb['leg_ramp_rate']:.2f} "
                 f"L(ID4) raw={mb['leg_raw'][0]} tgt={mb['leg_target_raw'][0]} st={mb['leg_status'][0]} T={mb['leg_temp'][0]}/{mb['leg_rotor_temp'][0]} age={mb['leg_age_ms'][0]}ms tq={mb['leg_torque_nm'][0]:+.2f}Nm "
                 f"R(ID3) raw={mb['leg_raw'][1]} tgt={mb['leg_target_raw'][1]} st={mb['leg_status'][1]} T={mb['leg_temp'][1]}/{mb['leg_rotor_temp'][1]} age={mb['leg_age_ms'][1]}ms tq={mb['leg_torque_nm'][1]:+.2f}Nm")
    for i in range(4):
        lines.append(f"  w{i}: sign={mb['sign'][i]:+d} ang={mb['angle'][i]} rpm={mb['rpm'][i]} cur={mb['current'][i]} "
                     f"T={mb['temp'][i]} cum={mb['cum_counts'][i]} theta={mb['theta'][i]:.5f} ref={mb['theta_ref'][i]:.5f} "
                     f"wref={mb['omega_ref'][i]:.3f} rref={mb['rpm_ref'][i]:.1f} eth={mb['e_theta'][i]:.5f} "
                     f"erpm={mb['e_rpm'][i]:.1f} I={mb['integral'][i]:.1f} out={mb['out_current'][i]} age={mb['age_ms'][i]}ms")
    return '\n'.join(lines)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--elf', type=Path, default=DEFAULT_ELF)
    ap.add_argument('--dap', required=True)
    ap.add_argument('--status', action='store_true')
    ap.add_argument('--arm', action='store_true'); ap.add_argument('--disarm', action='store_true')
    ap.add_argument('--release', action='store_true'); ap.add_argument('--estop', action='store_true')
    ap.add_argument('--reset-fault', action='store_true')
    ap.add_argument('--legs-hold', action='store_true')
    ap.add_argument('--legs-release', action='store_true')
    ap.add_argument('--legs-lower', action='store_true')
    ap.add_argument('--legs-enable', action='store_true')
    ap.add_argument('--legs-poll', action='store_true')
    ap.add_argument('--leg-kp', type=float, default=None)
    ap.add_argument('--leg-kd', type=float, default=None)
    ap.add_argument('--leg-ramp', type=float, default=None)
    ap.add_argument('--hold', action='store_true')
    ap.add_argument('--offset', type=float, default=None)
    ap.add_argument('--speed-all', type=float, default=None)
    ap.add_argument('--speed', nargs=4, type=float, default=None, metavar=('RF','LF','LR','RR'))
    ap.add_argument('--seconds', type=float, default=2.0)
    ap.add_argument('--param', nargs=2, action='append', metavar=('NAME', 'VALUE'))
    ap.add_argument('--interactive', action='store_true')
    ap.add_argument('--csv', type=Path)
    a = ap.parse_args()
    with Link(a.elf, a.dap) as link:
        def set_params():
            if a.param:
                for nm, val in a.param:
                    mb = link.send_cmd('set_param', PARAMS[nm], fbits(float(val)))
                    print(f'param {nm}={val} -> status={mb["status"]}')
        def log_csv(mb, t):
            if not a.csv: return
            hdr = not a.csv.exists()
            with open(a.csv, 'a', encoding='utf-8') as f:
                if hdr:
                    f.write('t,state,fault,out0,out1,out2,out3,rpm0,rpm1,rpm2,rpm3,theta0,theta1,theta2,theta3,ref0,ref1,ref2,ref3,eth0,eth1,eth2,eth3,erpm0,erpm1,erpm2,erpm3,int0,int1,int2,int3,cur0,cur1,cur2,cur3,temp0,temp1,temp2,temp3\n')
                row = [f'{t:.3f}', mb['state'], mb['fault']] + mb['out_current'] + mb['rpm'] + \
                      [f'{x:.5f}' for x in mb['theta']] + [f'{x:.5f}' for x in mb['theta_ref']] + \
                      [f'{x:.5f}' for x in mb['e_theta']] + [f'{x:.1f}' for x in mb['e_rpm']] + \
                      [f'{x:.1f}' for x in mb['integral']] + mb['current'] + mb['temp']
                f.write(','.join(str(x) for x in row) + '\n')
        if a.interactive:
            interactive(link, a, log_csv)
            return
        set_params()
        if a.offset is not None:
            mb = link.send_cmd('set_param', PARAMS['hold_offset'], fbits(a.offset))
            print(f'hold_offset={a.offset} status={mb["status"]}')
        if a.arm:
            print(status_text(link.send_cmd('arm')))
        if a.speed_all is not None or a.speed is not None:
            rpms = [a.speed_all]*4 if a.speed_all is not None else a.speed
            mb = link.send_cmd('arm')
            mb = link.send_cmd('speed', int(round(rpms[0])), int(round(rpms[1])), int(round(rpms[2])), int(round(rpms[3])))
            print('SPEED cmd status=', mb['status'])
            t0 = time.time()
            while time.time() - t0 < a.seconds:
                link.bump_hb(1, rpms)
                time.sleep(0.02)
                mb = link.read(); log_csv(mb, time.time() - t0)
            mb = link.send_cmd('release')
            print(status_text(mb))
        if a.hold:
            mb = link.send_cmd('hold')
            print(status_text(mb))
        if a.release: print(status_text(link.send_cmd('release')))
        if a.leg_kp is not None: link.write32(115, struct.unpack('<I', struct.pack('<f', a.leg_kp))[0])
        if a.leg_kd is not None: link.write32(116, struct.unpack('<I', struct.pack('<f', a.leg_kd))[0])
        if a.leg_ramp is not None: link.write32(117, struct.unpack('<I', struct.pack('<f', a.leg_ramp))[0])
        if a.legs_hold:
            mb = link.send_cmd('legs_hold'); time.sleep(0.7); print(status_text(link.read()))
        if a.legs_release:
            print(status_text(link.send_cmd('legs_release')))
        if a.legs_poll:
            link.send_cmd('legs_poll'); time.sleep(0.5); print(status_text(link.read()))
        if a.legs_enable:
            link.send_cmd('legs_enable'); time.sleep(0.5); print(status_text(link.read()))
        if a.legs_lower:
            link.send_cmd('legs_lower'); time.sleep(0.5); print(status_text(link.read()))
        if a.estop: print(status_text(link.send_cmd('estop')))
        if a.disarm: print(status_text(link.send_cmd('disarm')))
        if a.reset_fault: print(status_text(link.send_cmd('reset_fault')))
        if not any([a.arm,a.speed_all is not None,a.speed is not None,a.hold,a.release,a.estop,a.disarm,a.reset_fault,a.param,a.offset is not None,a.legs_hold,a.legs_release,a.legs_lower,a.legs_enable,a.legs_poll]):
            print(status_text(link.read()))

def interactive(link, a, log_csv):
    print(status_text(link.read()))
    print(__doc__)
    fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
    last = 0.0
    mode = 'idle'
    rpm = 30.0
    speed_dir = 1
    try:
        tty.setraw(fd)
        while True:
            r, _, _ = select.select([fd], [], [], 0.02)
            key = os.read(fd, 1).decode('latin1') if r else ''
            if key in ('q', 'Q', '\x03'):
                link.send_cmd('disarm'); break
            if key == 'a': print(status_text(link.send_cmd('arm'))); mode = 'armed'
            elif key == 'd': print(status_text(link.send_cmd('disarm'))); mode = 'idle'
            elif key == 'h': print(status_text(link.send_cmd('hold'))); mode = 'hold'
            elif key == 'r': print(status_text(link.send_cmd('release'))); mode = 'armed'
            elif key in ('x', 'X'): print(status_text(link.send_cmd('estop'))); mode = 'idle'
            elif key == 'f':
                link.send_cmd('arm')
                speed_dir = 1; link.send_cmd('speed', int(rpm), int(rpm), int(rpm), int(rpm)); mode = 'speed'; print(f'SPEED +{rpm} rpm')
            elif key == 'b':
                link.send_cmd('arm')
                speed_dir = -1; link.send_cmd('speed', -int(rpm), -int(rpm), -int(rpm), -int(rpm)); mode = 'speed'; print(f'SPEED -{rpm} rpm')
            elif key == ' ':
                link.send_cmd('release'); mode = 'armed'; print('RELEASE')
            elif key == '[': rpm = max(5, rpm - 5); print('rpm', rpm)
            elif key == ']': rpm = min(200, rpm + 5); print('rpm', rpm)
            if mode == 'speed':
                link.bump_hb(1, [int(speed_dir*rpm)]*4)
            now = time.time()
            if now - last > 0.2:
                last = now; mb = link.read(); print(status_text(mb)); log_csv(mb, now)
    finally:
        try: link.send_cmd('disarm')
        except Exception: pass
        termios.tcsetattr(fd, termios.TCSADRAIN, old)

if __name__ == '__main__':
    main()
