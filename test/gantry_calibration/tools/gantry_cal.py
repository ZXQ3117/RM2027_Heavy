#!/usr/bin/env python3
"""TASK-022 MC2 龙门架标定主机工具（CMSIS-DAP/OpenOCD 读写 g_gantry 邮箱）。
默认交互：a=解锁 ARM  d=关输出  h=保持  x=急停
           w/s=升降上/下点动（按一次开始，再按同键/空格停止）
           e/r=前伸/回退点动（同上）
           z=记录三点初始零位  1=记录升降下端 2=记录升降上端 3=记录前伸回退端 4=记录前伸前端
           [ / ]=降低/提高点动速度档  , / .=降低/提高电流档  q=退出（先关输出）
零位捕获前请先低速小位移确认方向，必要时用命令行 --sign 调整方向符号。"""
import argparse, json, os, re, select, socket, struct, subprocess, sys, tempfile, termios, time, tty
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEFAULT_ELF = ROOT / '.pio/build/gantry_cal/firmware.elf'
MAGIC = 0x4754434c
WORDS = 82
SIZE = WORDS * 4
FIELDS = ('magic cmd_seq cmd arg0 arg1 arg2 hb_seq jog_axis jog_dir jog_rpm jog_current '
          'cmd_ack_seq status state fault fault_detail '
          'sign0 sign1 sign2 zero_valid zero_counts0 zero_counts1 zero_counts2 '
          'pos0 pos1 pos2 raw_counts0 raw_counts1 raw_counts2 angle0 angle1 angle2 '
          'rpm0 rpm1 rpm2 current0 current1 current2 temp0 temp1 temp2 '
          'age0 age1 age2 lift_low0 lift_low1 lift_high0 lift_high1 ext_low ext_high '
          'endpoint_mask lift_common_min lift_common_max ext_min ext_max limit_mask '
          'rpm_param current_param sync_limit tick_ms fb_errors tx_frames tx_done tx_fail rx_frames '
          'restore_zero0 restore_zero1 restore_zero2 restore_lift_low0 restore_lift_low1 '
          'restore_lift_high0 restore_lift_high1 restore_ext_low restore_ext_high '
          'restore_sign0 restore_sign1 restore_sign2 restore_endpoint_mask '
          'res0 res1 res2 res3').split()
IDX = {n: i for i, n in enumerate(FIELDS)}
EXT_FIELDS = ('magic version length caps move_result move_reject move_done_mask move_group move_elapsed_ms '
              'move_target0 move_target1 move_target2 lift_diff_base lift_diff_now '
              'axis_ilim0 axis_ilim1 axis_ilim2 rpm_param current_param sync_limit '
              'log_capacity log_record_size move_reject_seq need_fresh_cmd hold_mask move_mask '
              'move_req_target0 move_req_target1 move_req_target2 move_ref0 move_ref1 move_ref2 '
              'lift_sync_err lift_arm_diff move_timeout_ms lift_progress_m '
              'pos_kp0 pos_kp1 pos_kp2 pos_kd0 pos_kd1 pos_kd2 '
              'vel_kff0 vel_kff1 vel_kff2 vel_kp0 vel_kp1 vel_kp2 vel_ki0 vel_ki1 vel_ki2 '
              'hold_kp0 hold_kp1 hold_kp2 hold_ki0 hold_ki1 hold_ki2 hold_kv0 hold_kv1 hold_kv2 '
              'ff_up0 ff_up1 ff_up2 ff_down0 ff_down1 ff_down2 hold_ff0 hold_ff1 hold_ff2').split()
EXT_IDX = {n: i for i, n in enumerate(EXT_FIELDS)}
SIGNED_EXT = set([n for n in EXT_FIELDS if n.startswith(('move_target','move_req_target','move_ref','lift_diff','axis_ilim','lift_sync_err')) or n in ('rpm_param','current_param','sync_limit')])
GC_EXT_MAGIC = 0x47545832
GC_EXT_VERSION = 2
GC_LOG_MAGIC = 0x474C4F47
GC_LOG_VERSION = 1
GC_LOG_WORDS = 42
MOVE_RESULTS = ['NONE','RUNNING','DONE','ABORTED','TIMEOUT','REJECTED']
MOVE_REJECTS = ['NONE','NOT_HOLD','UNCAL','FEEDBACK','RANGE','BUSY','GROUP','TARGET']
STATES = ['DISABLED', 'ARMED', 'JOG', 'STOPPING', 'HOLD', 'FAULT', 'MOVE']
FAULTS = ['NONE', 'FEEDBACK', 'SKEW', 'TEMP', 'OVERLOAD', 'ESTOP', 'DIRECTION', 'HOLD_LOST', 'LIMIT', 'INTERNAL']
CMDS = {'none': 0, 'arm': 1, 'disarm': 2, 'hold': 3, 'estop': 4, 'zero': 5,
        'set_sign': 6, 'record_endpoint': 7, 'set_param': 8, 'reset_fault': 9, 'restore_cal': 10, 'set_gain': 13,
        'move_to': 11, 'move_stop': 12}
EPS = {'lift_low': 0, 'lift_high': 1, 'ext_low': 2, 'ext_high': 3}
PARAMS = {'rpm': 0, 'current': 1, 'sync_limit': 2}
GAIN_IDS = {'pos_kp': 0, 'pos_kd': 1, 'vel_kff': 2, 'vel_kp': 3, 'vel_ki': 4,
            'hold_kp': 5, 'hold_ki': 6, 'hold_kv': 7, 'ff_up': 8, 'ff_down': 9, 'hold_ff': 10}
GAIN_AXES = {'left': 0, 'l': 0, 'id1': 0, '0': 0,
             'right': 1, 'r': 1, 'id2': 1, '1': 1,
             'ext': 2, 'extend': 2, 'id3': 2, '2': 2}
AXIS = {'lift': 0, 'extend': 1, '0': 0, '1': 1}
DIR = {'up': 1, 'down': -1, 'forward': 1, 'back': -1, 'fwd': 1, 'retract': -1, '1': 1, '-1': -1}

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
        self.ext_addr = self.log_hdr_addr = self.log_addr = None
        for line in out.splitlines():
            p = line.split()
            if len(p) >= 4 and p[3] == 'g_gantry':
                self.addr, self.size = int(p[0], 16), int(p[1], 16)
            elif len(p) >= 4 and p[3] == 'g_gantry_ext':
                self.ext_addr = int(p[0], 16)
            elif len(p) >= 4 and p[3] == 'g_gantry_log_hdr':
                self.log_hdr_addr = int(p[0], 16)
            elif len(p) >= 4 and p[3] == 'g_gantry_log':
                self.log_addr = int(p[0], 16)
        if self.addr is None: raise RuntimeError('ELF 缺少 g_gantry')
        if self.size != SIZE: raise RuntimeError(f'g_gantry size {self.size} != {SIZE}')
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
        self.sock.settimeout(5.0); self._prompt()
        mb = self.read()
        if mb['magic'] != MAGIC:
            self.close(); raise RuntimeError(f'g_gantry magic=0x{mb["magic"]:08x}，固件不匹配')
        self.seq = mb['cmd_seq']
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
        return self.read_words_from(0, count)
    def read_words_from(self, idx, count):
        out = self.cmd(f'mdw 0x{self.addr + idx*4:08x} {count}')
        vals = []
        for line in out.splitlines():
            m = re.search(r'0x[0-9a-fA-F]+:\s*(.*)', line)
            if m:
                for tok in m.group(1).split():
                    if re.fullmatch(r'[0-9a-fA-F]{8}', tok): vals.append(int(tok, 16))
        if len(vals) < count: raise RuntimeError('mdw 读取邮箱失败')
        return vals[:count]
    def read_word(self, idx):
        vals = self.read_words(idx + 1)
        v = vals[idx]
        return v - 0x100000000 if v >= 0x80000000 else v
    def read(self):
        vals = self.read_words(WORDS)
        mb = dict(zip(FIELDS, [v - 0x100000000 if v >= 0x80000000 else v for v in vals]))
        mb['magic'] = vals[0]
        return mb
    def _mdw_words(self, addr, count):
        out = self.cmd(f'mdw 0x{addr:08x} {count}')
        vals = []
        for line in out.splitlines():
            m = re.search(r'0x[0-9a-fA-F]+:\s*(.*)', line)
            if m:
                for tok in m.group(1).split():
                    if re.fullmatch(r'[0-9a-fA-F]{8}', tok): vals.append(int(tok, 16))
        if len(vals) < count: raise RuntimeError(f'mdw 0x{addr:08x} 读取失败')
        return vals[:count]
    def read_ext(self):
        if not self.ext_addr: return None
        try:
            vals = self._mdw_words(self.ext_addr, len(EXT_FIELDS))
        except Exception:
            return None
        ext = dict(zip(EXT_FIELDS, vals))
        if ext['magic'] != GC_EXT_MAGIC or ext['version'] != GC_EXT_VERSION or ext['length'] != len(EXT_FIELDS)*4:
            return None
        for k in SIGNED_EXT:
            if ext[k] >= 0x80000000: ext[k] -= 0x100000000
        return ext
    def read_log_header(self):
        if not self.log_hdr_addr: return None
        vals = self._mdw_words(self.log_hdr_addr, 8)
        hdr = dict(zip(('magic','version','record_size','capacity','head','count','total','tick_us'), vals))
        if hdr['magic'] != GC_LOG_MAGIC or hdr['version'] != GC_LOG_VERSION: return None
        if hdr['record_size'] != GC_LOG_WORDS*4 or hdr['capacity'] == 0: return None
        return hdr
    def dump_log(self, path):
        hdr = self.read_log_header()
        if not hdr or not self.log_addr:
            raise RuntimeError('固件无板端日志扩展或日志头无效')
        tmp = tempfile.mktemp(prefix='gantry_log_', suffix='.bin')
        old_timeout = self.sock.gettimeout()
        self.sock.settimeout(60.0)
        try:
            self.cmd(f'dump_image {tmp} 0x{self.log_addr:08x} {hdr["capacity"]*hdr["record_size"]}')
        finally:
            self.sock.settimeout(old_timeout)
        data = Path(tmp).read_bytes()
        try: Path(tmp).unlink()
        except OSError: pass
        if len(data) < hdr['capacity']*hdr['record_size']:
            raise RuntimeError('日志转储长度不足')
        cap = hdr['capacity']; rec_size = hdr['record_size']
        n = min(hdr['count'], cap)
        start = (hdr['head'] - n) % cap
        out_lines = []
        for k in range(n):
            idx = (start + k) % cap
            words = struct.unpack_from(f'<{GC_LOG_WORDS}I', data, idx*rec_size)
            def s32(x): return x - 0x100000000 if x & 0x80000000 else x
            rec = {'seq': k, 'time_ms': words[0],
                   'state_code': words[1] & 0xff, 'fault_code': (words[1]>>8)&0xff,
                   'move_result': (words[1]>>16)&0xff, 'move_reject': (words[1]>>24)&0xff,
                   'tx_frames': words[2], 'tx_done': words[3], 'tx_fail': words[4]}
            arr_names=('pos','target','vref','vphys','kff','pi','sync','u_before','u_after','fb_cur','fb_rpm')
            off=5
            for nm in arr_names:
                rec[nm]=[s32(words[off+i]) for i in range(3)]
                off+=3
            rec['age_ms']=[words[off+i] & 0x23ffffff & 0xffffff for i in range(3)]
            rec['temp_c']=[(words[off+i]>>24)&0xff for i in range(3)]
            rec['lift_diff']=s32(words[41])
            rec['state']=STATES[rec['state_code']] if rec['state_code']<len(STATES) else str(rec['state_code'])
            out_lines.append(json.dumps(rec, ensure_ascii=False))
        Path(path).write_text('\n'.join(out_lines) + ('\n' if out_lines else ''), encoding='utf-8')
        return hdr, n
    def send_neutral_hb(self, wait_s=0.03):
        self.write32(IDX['jog_axis'], 0); self.write32(IDX['jog_dir'], 0)
        self.write32(IDX['jog_rpm'], 0); self.write32(IDX['jog_current'], 0)
        self.bump_hb()
        time.sleep(wait_s)

    def close(self):
        if self.sock:
            try: self.sock.close()
            except OSError: pass
            self.sock = None
        if self.proc:
            # Horco CMSIS-DAP在OpenOCD graceful shutdown后可能卡死(CMD_INFO failed需物理重插)；
            # 仅关闭本地socket并直接结束OpenOCD进程，不发送shutdown命令。
            try:
                self.proc.kill()
                self.proc.wait(timeout=3)
            except Exception:
                pass
            self.proc = None
    def send_cmd(self, name, a0=0, a1=0, a2=0, timeout=1.0):
        self.seq = (self.seq + 1) & 0xffffffff
        self.write32(IDX['arg0'], a0); self.write32(IDX['arg1'], a1); self.write32(IDX['arg2'], a2)
        # 先清cmd、写新seq、再写cmd，避免SWD分次写的撕裂窗口
        self.write32(IDX['cmd'], CMDS['none']); self.write32(IDX['cmd_seq'], self.seq)
        self.write32(IDX['cmd'], CMDS[name])
        t0 = time.time()
        while time.time() - t0 < timeout:
            mb = self.read()
            if mb['cmd_ack_seq'] == self.seq:
                return mb
            time.sleep(0.01)
        raise TimeoutError(f'命令 {name} 未确认')
    def restore_cal(self, path):
        cal = json.loads(Path(path).read_text(encoding='utf-8'))
        sign = cal.get('sign', [1, 1, 1])
        zero = cal.get('zero_counts', [0, 0, 0])
        ll = cal.get('lift_low', [0, 0]); lh = cal.get('lift_high', [0, 0])
        for i in range(3):
            self.write32(IDX[f'restore_sign{i}'], sign[i])
            self.write32(IDX[f'restore_zero{i}'], zero[i])
        for i in range(2):
            self.write32(IDX[f'restore_lift_low{i}'], ll[i])
            self.write32(IDX[f'restore_lift_high{i}'], lh[i])
        self.write32(IDX['restore_ext_low'], cal.get('ext_low', 0))
        self.write32(IDX['restore_ext_high'], cal.get('ext_high', 0))
        self.write32(IDX['restore_endpoint_mask'], cal.get('endpoint_mask', 0))
        self.seq = (self.seq + 1) & 0xffffffff
        self.write32(IDX['arg0'], 0); self.write32(IDX['arg1'], 0); self.write32(IDX['arg2'], 0)
        self.write32(IDX['cmd'], CMDS['none']); self.write32(IDX['cmd_seq'], self.seq)
        self.write32(IDX['cmd'], CMDS['restore_cal'])
        t0 = time.time()
        while time.time() - t0 < 1.0:
            mb = self.read()
            if mb['cmd_ack_seq'] == self.seq:
                return mb
            time.sleep(0.01)
        raise TimeoutError('restore_cal 未确认')

    def send_hb(self, axis, direction, rpm, current):
        self.write32(IDX['jog_axis'], axis); self.write32(IDX['jog_dir'], direction)
        self.write32(IDX['jog_rpm'], rpm); self.write32(IDX['jog_current'], current)
        self.bump_hb()
    def bump_hb(self):
        self.hb = (self.hb + 1) & 0xffffffff
        self.write32(IDX['hb_seq'], self.hb)

def status_text(mb, ext=None):
    axes = []
    for i in range(3):
        axes.append(f"a{i}:ang={mb[f'angle{i}']} rpm={mb[f'rpm{i}']} cur={mb[f'current{i}']} "
                    f"T={mb[f'temp{i}']} raw={mb[f'raw_counts{i}']} pos={mb[f'pos{i}']} age={mb[f'age{i}']}ms")
    st = STATES[mb['state']] if mb['state'] < len(STATES) else str(mb['state'])
    ft = FAULTS[mb['fault']] if mb['fault'] < len(FAULTS) else str(mb['fault'])
    lines = [f"state={st} fault={ft}({mb['fault_detail']}) zero_valid={mb['zero_valid']} "
             f"sign=[{mb['sign0']},{mb['sign1']},{mb['sign2']}]",
             f"hold_input_lost={mb['res0'] & 1} "
             f"endpoints=0x{mb['endpoint_mask']:x} limits=0x{mb['limit_mask']:x} "
             f"lift=[{mb['lift_common_min']},{mb['lift_common_max']}] ext=[{mb['ext_min']},{mb['ext_max']}]",
             f"tx={mb['tx_frames']}/{mb['tx_done']} fail={mb['tx_fail']} rx={mb['rx_frames']} fb_err={mb['fb_errors']}"]
    if ext:
        mr = MOVE_RESULTS[ext['move_result']] if ext['move_result'] < len(MOVE_RESULTS) else str(ext['move_result'])
        mrj = MOVE_REJECTS[ext['move_reject']] if ext['move_reject'] < len(MOVE_REJECTS) else str(ext['move_reject'])
        lines.append(f"ext_move=result:{mr} reject:{mrj} done=0x{ext['move_done_mask']:x} group={ext['move_group']} "
                     f"elapsed={ext['move_elapsed_ms']}ms targets=[{ext['move_target0']},{ext['move_target1']},{ext['move_target2']}] "
                     f"requested=[{ext['move_req_target0']},{ext['move_req_target1']},{ext['move_req_target2']}] "
                     f"ref=[{ext['move_ref0']},{ext['move_ref1']},{ext['move_ref2']}] "
                     f"sync_err={ext['lift_sync_err']} progress={ext['lift_progress_m']/1000.0:.3f} "
                     f"axis_ilim=[{ext['axis_ilim0']},{ext['axis_ilim1']},{ext['axis_ilim2']}] "
                     f"lift_diff={ext['lift_diff_base']}/{ext['lift_diff_now']} need_fresh={ext['need_fresh_cmd']} "
                     f"hold_mask=0x{ext['hold_mask']:x} move_mask=0x{ext['move_mask']:x} "
                     f"log_cap={ext['log_capacity']}x{ext['log_record_size']}B")
        lines.append("gains: " + " ".join(
            f"a{i}[kp={ext[f'pos_kp{i}']/1000:.2f} kd={ext[f'pos_kd{i}']/1000:.2f} "
            f"vff={ext[f'vel_kff{i}']/1000:.2f} vkp={ext[f'vel_kp{i}']/1000:.2f} vki={ext[f'vel_ki{i}']/1000:.2f} "
            f"hkp={ext[f'hold_kp{i}']/1000:.2f} hki={ext[f'hold_ki{i}']/1000:.2f} hkv={ext[f'hold_kv{i}']/1000:.2f} "
            f"ffu={ext[f'ff_up{i}']} ffd={ext[f'ff_down{i}']} hff={ext[f'hold_ff{i}']}]" for i in range(3)))
    lines += ['  ' + a for a in axes]
    return '\n'.join(lines)

def log_json(path, rec):
    if not path: return
    rec['time'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    with open(path, 'a', encoding='utf-8') as f:
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')

def wait_still(link, timeout=3.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        mb = link.read()
        if all(abs(mb[f'rpm{i}']) <= 5 for i in range(3)):
            return mb
        time.sleep(0.05)
    return link.read()

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--elf', type=Path, default=DEFAULT_ELF)
    ap.add_argument('--dap', required=True)
    ap.add_argument('--log', type=Path)
    ap.add_argument('--status', action='store_true')
    ap.add_argument('--arm', action='store_true'); ap.add_argument('--disarm', action='store_true')
    ap.add_argument('--hold', action='store_true'); ap.add_argument('--estop', action='store_true')
    ap.add_argument('--reset-fault', action='store_true')
    ap.add_argument('--zero', action='store_true')
    ap.add_argument('--sign', nargs=2, action='append', metavar=('AXIS', 'SIGN'))
    ap.add_argument('--param', nargs=2, action='append', metavar=('NAME', 'VALUE'))
    ap.add_argument('--gain', nargs=3, action='append', metavar=('AXIS', 'NAME', 'VALUE'), help='gantry_position: 按轴设PID增益(AXIS=left/right/ext, NAME=pos_kp/pos_kd/vel_kff/vel_kp/vel_ki/hold_kp/hold_ki/hold_kv, VALUE单位为1)')
    ap.add_argument('--record', choices=sorted(EPS))
    ap.add_argument('--mm', type=float)
    ap.add_argument('--jog', nargs=2, metavar=('AXIS', 'DIR'))
    ap.add_argument('--seconds', type=float, default=1.0)
    ap.add_argument('--rpm', type=int, default=25)
    ap.add_argument('--current', type=int, default=1500)
    ap.add_argument('--stop-at', type=int, help='jog 时当该轴物理 pos 达到目标前按减速距离提前发送保持（当前用于 extend 轴2）')
    ap.add_argument('--interactive', action='store_true')
    ap.add_argument('--restore-cal', type=Path, help='从JSON恢复方向/相对端点，并以当前编码基准重建零位（要求机构已在确认过的物理初始位）')
    ap.add_argument('--move-height', type=int, help='gantry_position: 左右升降到同一目标高度 counts（相对标定零点）')
    ap.add_argument('--move-lift', nargs=2, type=int, metavar=('LEFT','RIGHT'), help='gantry_position: 左右升降各自目标 counts')
    ap.add_argument('--move-extend', type=int, help='gantry_position: 前伸目标 counts')
    ap.add_argument('--move-stop', action='store_true', help='gantry_position: 受控停止定点运动并保持停点')
    ap.add_argument('--dump-log', type=Path, help='gantry_position: 通过SWD转储板端4ms环形日志为JSONL')
    a = ap.parse_args()
    with Link(a.elf, a.dap) as link:
        def show(mb):
            print(status_text(mb, link.read_ext()))
        def require_position_ext(link):
            ext = link.read_ext()
            if not ext:
                raise RuntimeError('扩展邮箱不可用：该固件不是 gantry_position v2 或读取失败，禁止继续动作')
            if ext.get('version') != 2 or ext.get('length') != len(EXT_FIELDS)*4 or (ext.get('caps', 0) & 3) != 3:
                raise RuntimeError(f"扩展邮箱版本/长度/能力不匹配: version={ext.get('version')} length={ext.get('length')} caps={ext.get('caps')}")
            return ext
        def wait_move(link, timeout_s=None):
            t0=time.time(); last=0
            ext0=require_position_ext(link)
            if timeout_s is None:
                budget_ms = ext0.get('move_timeout_ms', 0) or 0
                timeout_s = (budget_ms / 1000.0 + 2.0) if budget_ms > 0 else 0.3
            st=link.read()
            while st['state']==6 and time.time()-t0<timeout_s:
                link.bump_hb(); time.sleep(0.05)
                st=link.read()
                ext=link.read_ext()
                if time.time()-last>0.5:
                    last=time.time()
                    print(f"moving... pos=[{st['pos0']},{st['pos1']},{st['pos2']}] elapsed={ext['move_elapsed_ms'] if ext else '?'}ms")
            host_timeout = (st['state']==6)
            if host_timeout:
                print('HOST_TIMEOUT 等待超过板端超时预算，发送受控停止 move_stop')
                link.send_cmd('move_stop')
                t_stop=time.time()
                while time.time()-t_stop<5.0:
                    link.bump_hb(); time.sleep(0.05); st=link.read()
                    if st['state']!=6: break
                if st['state']==6:
                    print('HOST_STOP_UNCONFIRMED 受控停止未在5s内确认')
                else:
                    print(f"HOST_STOP_CONFIRMED state={STATES[st['state']] if st['state']<len(STATES) else st['state']}")
            ext=link.read_ext()
            if st['state']==5:
                print(f"FAULT {FAULTS[st['fault']] if st['fault']<len(FAULTS) else st['fault']} detail={st['fault_detail']}")
            elif ext:
                res = MOVE_RESULTS[ext['move_result']] if ext['move_result']<len(MOVE_RESULTS) else str(ext['move_result'])
                rej = MOVE_REJECTS[ext['move_reject']] if ext['move_reject']<len(MOVE_REJECTS) else str(ext['move_reject'])
                if res == 'DONE' and not host_timeout: print(f"到达目标 DONE; reject={rej}")
                elif res == 'TIMEOUT' or host_timeout: print(f"TIMEOUT 未在时限内稳定到位; reject={rej}")
                elif res == 'ABORTED': print(f"ABORTED 运动已中止; reject={rej}")
                elif res == 'REJECTED': print(f"REJECTED 指令被拒绝: {rej}")
                else: print(f"运动结果 {res}; reject={rej}")
            else:
                print('无扩展结果可用')
            show(st)
            return st, ext
        def ensure_hold(link):
            require_position_ext(link)
            st = link.read()
            if st['state'] == 5:
                raise RuntimeError(f"FAULT {FAULTS[st['fault']] if st['fault']<len(FAULTS) else st['fault']}，请先排障")
            if st['state'] == 0:
                st = link.send_cmd('arm')
            elif st['state'] != 4:
                raise RuntimeError(f"当前状态不是 HOLD(4)，无法下达定点: state={STATES[st['state']] if st['state']<len(STATES) else st['state']}")
            return st
        def run_one():
            if a.restore_cal:
                print('注意：restore_cal 需要机构当前处于确认过的物理初始位；固件将用当前反馈重建零位（忽略JSON旧zero_counts）')
                mb = link.restore_cal(a.restore_cal); show(mb)
            if a.sign:
                for ax, sg in a.sign:
                    mb = link.send_cmd('set_sign', int(ax), int(sg)); show(mb)
            if a.param:
                for nm, val in a.param:
                    mb = link.send_cmd('set_param', PARAMS[nm], int(val)); show(mb)
            if a.gain:
                require_position_ext(link)
                for axn, gnm, gval in a.gain:
                    ax = GAIN_AXES[axn.lower()]; gid = GAIN_IDS[gnm.lower()]
                    if gid >= 8:
                        iv = int(round(float(gval)))  # ff_up/ff_down raw units
                    else:
                        iv = int(round(float(gval) * 1000.0))
                    mb = link.send_cmd('set_gain', ax, gid, iv); show(mb)
                    print(f"set_gain axis={ax} {gnm}={iv if gid>=8 else iv/1000.0}")
            if a.arm:
                mb = link.send_cmd('arm'); show(mb)
            if a.zero:
                mb = wait_still(link); mb = link.send_cmd('zero'); show(mb)
                log_json(a.log, {'op':'zero', 'status':mb['status'], 'zero_counts':[mb[f'zero_counts{i}'] for i in range(3)]})
            if a.record:
                mb = wait_still(link); mb = link.send_cmd('record_endpoint', EPS[a.record])
                show(mb)
                rec={'op':'record_endpoint','kind':a.record,'status':mb['status'],
                     'raw':[mb[f'raw_counts{i}'] for i in range(3)],'pos':[mb[f'pos{i}'] for i in range(3)],
                     'lift_low':[mb['lift_low0'],mb['lift_low1']],'lift_high':[mb['lift_high0'],mb['lift_high1']],
                     'ext_low':mb['ext_low'],'ext_high':mb['ext_high'],
                     'lift_common':[mb['lift_common_min'],mb['lift_common_max']],
                     'ext_range':[mb['ext_min'],mb['ext_max']], 'mm':a.mm}
                log_json(a.log, rec)
            if a.jog:
                ax = AXIS[a.jog[0]]; dr = DIR[a.jog[1]]
                st0 = link.read()
                if st0['state'] == 0:
                    link.send_cmd('arm')
                elif st0['state'] == 5:
                    raise RuntimeError(f"FAULT {st0['fault']}，请先排障/复位")
                link.send_neutral_hb()
                link.send_hb(ax, dr, a.rpm, a.current)  # 写一次点动字段，从HOLD直接切换不重ARM
                t0 = time.time(); last = 0
                while time.time() - t0 < a.seconds:
                    link.bump_hb()
                    time.sleep(0.02)
                    blk = link.read_words_from(IDX['state'], IDX['pos2'] - IDX['state'] + 1)
                    st = blk[0]
                    if st in (3, 4, 5) and (time.time() - t0) > 0.1:  # STOPPING/HOLD/FAULT
                        break
                    if a.stop_at is not None:
                        pos = blk[IDX['pos2'] - IDX['state']] if ax == 1 else blk[IDX['pos0'] - IDX['state']]
                        if pos >= 0x80000000: pos -= 0x100000000
                        v_counts = abs(a.rpm) * 8192.0 / 60.0
                        stop_dist = v_counts * v_counts / (2.0 * 9000.0)
                        if (dr > 0 and pos >= a.stop_at - stop_dist - 150) or (dr < 0 and pos <= a.stop_at + stop_dist + 150):
                            break
                mb = link.send_cmd('hold'); show(mb)
            if a.hold: print(status_text(link.send_cmd('hold')))
            if a.estop:
                mb = link.send_cmd('estop'); show(mb); log_json(a.log, {'op':'estop'})
            if a.disarm:
                mb = link.send_cmd('disarm'); show(mb)
            if a.reset_fault:
                mb = link.send_cmd('reset_fault'); show(mb)
            if a.move_stop:
                mb = link.send_cmd('move_stop'); show(mb)
            if a.move_height is not None or a.move_lift or a.move_extend is not None:
                ensure_hold(link)
                if a.move_height is not None:
                    cmdargs = (0, int(a.move_height), int(a.move_height))
                elif a.move_lift:
                    cmdargs = (0, int(a.move_lift[0]), int(a.move_lift[1]))
                else:
                    cmdargs = (1, int(a.move_extend), 0)
                mb = link.send_cmd('move_to', *cmdargs)
                ext = link.read_ext()
                if mb.get('status', 0) != 0:
                    rej = MOVE_REJECTS[ext['move_reject']] if ext and ext['move_reject']<len(MOVE_REJECTS) else '?'
                    print(f"REJECTED 定点命令被拒绝: {rej}")
                    show(mb)
                else:
                    wait_move(link)
            if a.dump_log:
                try:
                    hdr, n = link.dump_log(a.dump_log)
                    print(f"LOG_DUMP_OK file={a.dump_log} records={n} tick_us={hdr.get('tick_us')} capacity={hdr.get('capacity')}")
                except Exception as e:
                    print(f"LOG_DUMP_ERROR {e}")
        if a.interactive:
            interactive(link, a)
        elif any([a.sign,a.param,a.gain,a.arm,a.zero,a.record,a.jog,a.hold,a.estop,a.disarm,a.reset_fault,a.restore_cal,
                  a.move_height is not None, a.move_lift, a.move_extend is not None, a.move_stop, a.dump_log]):
            run_one()
        else:
            mb = link.read(); print(status_text(mb, link.read_ext()))
            if a.status: return

def interactive(link, a):
    rpm_levels = [10, 25, 50, 100, 200]; cur_levels = [800, 1500, 3000, 4000, 6000]
    level = 2
    fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
    print(status_text(link.read(), link.read_ext()))
    print(__doc__)
    jog = None  # (axis, dir)
    last_status = 0
    try:
        tty.setraw(fd)
        while True:
            timeout = 0.03
            r, _, _ = select.select([fd], [], [], timeout)
            key = os.read(fd, 1).decode('latin1') if r else ''
            if key in ('q', 'Q', '\x03'):
                if jog: link.send_cmd('hold'); jog = None
                link.send_cmd('disarm')
                break
            if key == 'a':
                print(status_text(link.send_cmd('arm')))
            elif key == 'd':
                mb = link.send_cmd('disarm'); jog = None; print(status_text(mb))
            elif key == 'h':
                mb = link.send_cmd('hold'); jog = None; print(status_text(mb))
            elif key in ('x', 'X'):
                mb = link.send_cmd('estop'); jog = None; print(status_text(mb))
            elif key == 'r' and False:
                pass
            elif key in ('w', 's', 'e', 'r'):
                req = {'w': (0, 1), 's': (0, -1), 'e': (1, 1), 'r': (1, -1)}[key]
                if jog == req:
                    mb = link.send_cmd('hold'); jog = None; print('停止→保持\n' + status_text(mb))
                else:
                    jog = req
                    link.send_neutral_hb(0.03)
                    print(f"点动 {'升降' if req[0]==0 else '前伸'} {'+' if req[1]>0 else '-'} "
                          f"rpm={rpm_levels[level]} current={cur_levels[level]}")
            elif key == ' ':
                if jog:
                    mb = link.send_cmd('hold'); jog = None; print(status_text(mb))
            elif key == 'z':
                mb = wait_still(link); mb = link.send_cmd('zero'); print(status_text(mb));
                log_json(a.log, {'op':'zero','status':mb['status'],'zero_counts':[mb[f'zero_counts{i}'] for i in range(3)]})
            elif key in ('1','2','3','4'):
                kind = {'1':'lift_low','2':'lift_high','3':'ext_low','4':'ext_high'}[key]
                mb = wait_still(link); mb = link.send_cmd('record_endpoint', EPS[kind]); print(status_text(mb))
                log_json(a.log, {'op':'record_endpoint','kind':kind,'status':mb['status'],
                                 'raw':[mb[f'raw_counts{i}'] for i in range(3)],'pos':[mb[f'pos{i}'] for i in range(3)]})
            elif key == '[': level = max(0, level-1); print(f'速度/电流档 -> {rpm_levels[level]}rpm/{cur_levels[level]}')
            elif key == ']': level = min(len(rpm_levels)-1, level+1); print(f'速度/电流档 -> {rpm_levels[level]}rpm/{cur_levels[level]}')
            if jog:
                link.send_hb(jog[0], jog[1], rpm_levels[level], cur_levels[level])
            now = time.time()
            if now - last_status > 0.25:
                last_status = now
                print(status_text(link.read(), link.read_ext()))
    finally:
        try: link.send_cmd('hold')
        except Exception: pass
        try: link.send_cmd('disarm')
        except Exception: pass
        termios.tcsetattr(fd, termios.TCSADRAIN, old)

if __name__ == '__main__':
    main()
