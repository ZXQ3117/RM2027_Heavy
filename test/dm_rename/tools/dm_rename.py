#!/usr/bin/env python3
"""TASK-021 MC02 达妙 ESC_ID 改号主机工具（经 CMSIS-DAP/OpenOCD 读写 g_dm_rename 邮箱）。
固件端完成全部 CAN3 事务、安全核对、写/保存与回读；本工具只下发命令并记录结果。
只读扫描/读取请烧录 dm_rename_ro；改号必须烧录 dm_rename_write（write_enabled=1）。"""
import argparse, json, re, socket, struct, subprocess, sys, tempfile, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
ROOT_DIR = ROOT.parent.parent
DEFAULT_ELF = ROOT / '.pio/build/dm_rename_ro/firmware.elf'
MAGIC = 0x444d524e
SIZE = 796
RESULTS = ['OK','SCANNED','CHANGED','MATCHED','INVALID','AMBIGUOUS','CHECK_FAILED',
           'WRITE_FAILED','TEMPORARY','STORE_UNCONFIRMED','VERIFY_FAILED','READ_OK']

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

def symbol(elf, name):
    out = subprocess.check_output(['arm-none-eabi-nm','-S',str(elf)], text=True)
    for line in out.splitlines():
        p = line.split()
        if len(p) >= 4 and p[3] == name:
            return int(p[0],16), int(p[1],16)
    raise RuntimeError(f'symbol {name} not found')

def resolve_dap(serial):
    if not serial or not re.fullmatch(r'[A-Za-z0-9_-]{4,80}', serial):
        raise ValueError('--dap requires >=4 char CMSIS-DAP serial suffix')
    exact, matches = [], []
    for d in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if (d/'idVendor').read_text().strip().lower() != 'faed': continue
            sn = (d/'serial').read_text().strip()
        except OSError: continue
        if sn == serial: exact.append(sn)
        elif sn.lower().endswith(serial.lower()): matches.append(sn)
    if len(exact) == 1: return exact[0]
    if len(matches) == 1: return matches[0]
    raise ValueError(f'DAP serial {serial} not uniquely matched: exact={exact} partial={matches}')

class Link:
    def __init__(self, elf, dap):
        self.openocd, self.scripts = find_openocd()
        self.addr, self.size = symbol(elf, 'g_dm_rename')
        if self.size != SIZE:
            raise RuntimeError(f'g_dm_rename size {self.size} != {SIZE}, update tool layout')
        self.serial = resolve_dap(dap)
        self.proc = self.sock = None
    def __enter__(self):
        s = socket.socket(); s.bind(('127.0.0.1',0)); port = s.getsockname()[1]; s.close()
        cmd = [str(self.openocd), '-s', str(self.scripts), '-f', 'interface/cmsis-dap.cfg',
               '-c', f'adapter serial {self.serial}', '-c', 'transport select swd',
               '-f', 'target/stm32h7x.cfg', '-c', 'gdb port disabled', '-c', 'tcl port disabled',
               '-c', f'telnet port {port}', '-c', 'init']
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        deadline = time.time()+5
        while time.time() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError('OpenOCD start failed: ' + self.proc.stdout.read()[-800:])
            try:
                self.sock = socket.create_connection(('127.0.0.1',port), timeout=1); break
            except OSError: time.sleep(0.05)
        if not self.sock: raise RuntimeError('OpenOCD telnet timeout')
        self.sock.settimeout(2.0); self._prompt()
        m = self.read32(self.addr)
        if m != MAGIC:
            self.close(); raise RuntimeError(f'g_dm_rename magic=0x{m:08x}, wrong firmware')
        return self
    def __exit__(self, *a): self.close()
    def _prompt(self):
        data = b''
        while b'> ' not in data and b'\x1a' not in data:
            c = self.sock.recv(4096)
            if not c: break
            data += c
        return data.decode('utf-8','replace')
    def cmd(self, text):
        self.sock.sendall((text+'\n').encode()); out = self._prompt()
        if 'Error' in out: raise RuntimeError(f'OpenOCD failed {text}: {out.strip()}')
        return out
    def read32(self, addr):
        out = self.cmd(f'mdw 0x{addr:08x} 1')
        m = re.search(r'0x[0-9a-fA-F]+:\s*([0-9a-fA-F]+)', out)
        if not m: raise RuntimeError('mdw parse: '+out)
        return int(m.group(1),16)
    def write32(self, addr, val): self.cmd(f'mww 0x{addr:08x} 0x{val & 0xffffffff:08x}')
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
    def mailbox(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td)/'mb.bin'
            self.cmd(f'dump_image {p} 0x{self.addr:08x} 0x{SIZE:x}')
            raw = p.read_bytes()
        if len(raw) != SIZE: raise RuntimeError('mailbox dump size mismatch')
        u = struct.unpack_from('<23I', raw, 0)
        keys = ('magic','seq','cmd','arg_dev','arg_rid','arg_value','status','result',
                'write_enabled','tx_frames','tx_done','tx_fail','rx_replies','rx_mismatch',
                'timeouts','last_reply_dev','last_reply_rid','last_reply_value',
                'last_old_present','last_new_present','present_count','ack_write','ack_save')
        mb = dict(zip(keys,u))
        devs = {}
        for dev in range(1,9):
            off = 92 + (dev-1)*44  # Note: struct dev[16] index dev! offset 92+dev*44
        devs = {}
        for dev in range(1,9):
            off = 92 + dev*44
            vals = struct.unpack_from('<5I3f2I1I', raw, off)
            devs[dev] = dict(present=vals[0], esc_id=vals[1], master=vals[2], mode=vals[3],
                             version=vals[4], pmax=vals[5], vmax=vals[6], tmax=vals[7],
                             rid9=vals[8], rid35=vals[9], valid=vals[10])
        mb['dev'] = devs
        return mb
    def run_cmd(self, cmd, dev=0, rid=0, value=0, timeout=5.0):
        mb = self.mailbox()
        seq = (mb['seq'] + 1) & 0xffffffff
        self.write32(self.addr+12, dev)
        self.write32(self.addr+16, rid)
        self.write32(self.addr+20, value)
        self.write32(self.addr+4, seq)
        self.write32(self.addr+8, cmd)   # trigger last
        t0 = time.time()
        while time.time()-t0 < timeout:
            mb = self.mailbox()
            if mb['seq'] == seq and mb['status'] in (2,3): return mb
            time.sleep(0.03)
        raise TimeoutError('firmware command timeout')

def summarize(mb):
    return {'result': RESULTS[mb['result']] if mb['result'] < len(RESULTS) else mb['result'],
            'status': mb['status'], 'write_enabled': mb['write_enabled'],
            'tx_frames': mb['tx_frames'], 'tx_done': mb['tx_done'], 'tx_fail': mb['tx_fail'],
            'rx_replies': mb['rx_replies'], 'rx_mismatch': mb['rx_mismatch'],
            'timeouts': mb['timeouts'], 'ack_write': mb['ack_write'], 'ack_save': mb['ack_save'],
            'last_old_present': mb['last_old_present'], 'last_new_present': mb['last_new_present'],
            'present_count': mb['present_count'],
            'last_reply': {'dev': mb['last_reply_dev'], 'rid': mb['last_reply_rid'],
                           'value': mb['last_reply_value']}}

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--elf', type=Path, default=DEFAULT_ELF)
    ap.add_argument('--dap', required=True)
    ap.add_argument('--json', type=Path, help='append JSON record for pre/post/power-cycle verification')
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--scan', action='store_true')
    g.add_argument('--read', action='store_true')
    g.add_argument('--write-esc', nargs=2, type=int, metavar=('OLD','NEW'))
    ap.add_argument('--dev', type=int, default=0)
    ap.add_argument('--rid', type=int, default=8)
    ap.add_argument('--note', default='')
    a = ap.parse_args()
    with Link(a.elf, a.dap) as link:
        if a.scan:
            mb = link.run_cmd(1, timeout=3.0)
            rec = {'op':'scan', 'note':a.note, 'summary':summarize(mb), 'dev':mb['dev']}
            for d in range(1,9):
                v = mb['dev'][d]
                if v['present']:
                    print(f"dev{d}: esc={v['esc_id']} master={v['master']} mode={v['mode']} ver=0x{v['version']:08x} "
                          f"pmax={v['pmax']:.2f} vmax={v['vmax']:.2f} tmax={v['tmax']:.2f} rid9={v['rid9']} rid35={v['rid35']} valid={v['valid']}")
            print('result=%s present=%d write_enabled=%d' % (summarize(mb)['result'], mb['present_count'], mb['write_enabled']))
        elif a.read:
            mb = link.run_cmd(2, dev=a.dev, rid=a.rid)
            rec = {'op':'read', 'note':a.note, 'dev':a.dev, 'rid':a.rid, 'summary':summarize(mb)}
            print(f"dev{a.dev} rid{a.rid} result={summarize(mb)['result']} value=0x{mb['last_reply_value']:08x} ({mb['last_reply_value']})")
        else:
            old, new = a.write_esc
            mb0 = link.mailbox()
            if not mb0['write_enabled']:
                raise SystemExit('firmware is read-only (dm_rename_ro); flash dm_rename_write for authorized ESC_ID change')
            mb = link.run_cmd(3, dev=old, value=new, timeout=3.0)
            rec = {'op':'write_esc', 'old':old, 'new':new, 'note':a.note,
                   'summary':summarize(mb), 'dev_after':mb['dev']}
            print(json.dumps(rec['summary'], ensure_ascii=False))
        rec['time'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        print(json.dumps(rec, ensure_ascii=False))
        if a.json:
            a.json.parent.mkdir(parents=True, exist_ok=True)
            with open(a.json,'a',encoding='utf-8') as f:
                f.write(json.dumps(rec, ensure_ascii=False)+'\n')
if __name__ == '__main__':
    main()
