#!/usr/bin/env python3
"""TASK-036 Pitch 只读/限位标定与调试工具（SWD 读取 g_pitch mailbox）。
用法示例：
  python3 tools/pitch_tool.py --dap 305410062834 --status
  python3 tools/pitch_tool.py --dap 305410062834 --watch 10
  python3 tools/pitch_tool.py --dap 305410062834 --capture-zero
  python3 tools/pitch_tool.py --dap 305410062834 --record-low   # 机械下限位处执行
  python3 tools/pitch_tool.py --dap 305410062834 --record-high  # 机械上限位处执行
"""
import argparse, os, re, socket, subprocess, sys, time
from pathlib import Path
MAGIC = 0x50495443
CMD_MAGIC = 0x50495401
FIELDS = (
 'magic version readonly state fault mode mode_confirmed enabled hb_seq cmd_seq cmd arg0 arg1 cmd_ack_seq status '
 'pitch_angle_mrad pitch_vel_mradps pitch_raw pitch_rpm pitch_current pitch_temp_c pitch_age_ms pitch_frames pitch_bad '
 'pitch_zero_valid pitch_zero_counts limits_valid low_recorded high_recorded angle_min_mrad angle_max_mrad '
 'target_mrad vel_ref_mradps out_cmd vel_kp_milli vel_ki_milli vel_kff_milli angle_kp_milli angle_kd_milli angle_ki_milli vel_limit_mrad out_limit_raw velocity_open target_vel_mradps cal_save_ok cal_save_count cal_load_ok lock_raw lock_rpm lock_current lock_temp_c lock_age_ms lock_frames '
 'imu_ready imu_calibrated imu_valid imu_acc_id imu_gyro_id imu_pitch_mrad imu_roll_mrad imu_yaw_mrad '
 'imu_pitch_rate_mradps imu_roll_rate_mradps imu_yaw_rate_mradps imu_accel_z_mg imu_samples imu_errors '
 'tx_frames tx_ok tx_fail tx_last_id rx_frames').split()
IDX = {n:i for i,n in enumerate(FIELDS)}
WORDS = len(FIELDS)
CMDS = {'enable':1,'disable':2,'estop':3,'reset_fault':4,'set_target':5,'capture_zero':6,'set_mode':7,'record_low':8,'record_high':9,'set_dir':10,'set_gain':11,'set_vel_open':12,'set_vel_target':13,'set_limits_mrad':14}
STATES = {0:'OFF',1:'ARMED',2:'FAULT',3:'READONLY'}
FAULTS = {0:'NONE',1:'FEEDBACK',2:'TEMP',3:'ANGLE_JUMP',4:'OVERSPEED',5:'LIMIT',6:'ESTOP',7:'HB'}
MODES = {0:'UNKNOWN',1:'VOLTAGE',2:'CURRENT'}

def find_openocd():
    for c in (Path.home()/'.platformio/packages/tool-openocd/bin/openocd', Path('/usr/bin/openocd'), Path('/usr/local/bin/openocd')):
        if c.is_file(): return c, c.parent.parent/'openocd/scripts'
    raise FileNotFoundError('openocd not found')

def find_nm():
    for n in ('arm-none-eabi-nm', str(Path.home()/'.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm')):
        try:
            subprocess.check_output([n,'--version'],stderr=subprocess.DEVNULL); return n
        except Exception: pass
    raise FileNotFoundError('arm-none-eabi-nm not found')

class Link:
    def __init__(self, elf, dap):
        self.elf=Path(elf)
        if not self.elf.is_file(): raise RuntimeError(f'ELF 不存在: {elf}')
        out=subprocess.check_output([find_nm(),'-S',str(self.elf)],text=True)
        self.addr=self.size=None
        for l in out.splitlines():
            p=l.split()
            if len(p)>=4 and p[3]=='g_pitch':
                self.addr=int(p[0],16); self.size=int(p[1],16)
        if self.addr is None: raise RuntimeError('ELF 缺少 g_pitch，确认使用 pitch_readonly/pitch_control ELF')
        if self.size != WORDS*4: raise RuntimeError(f'g_pitch size {self.size} != {WORDS*4}')
        self.openocd,self.scripts=find_openocd(); self.serial=dap; self.proc=self.sock=None
    def __enter__(self):
        s=socket.socket(); s.bind(('127.0.0.1',0)); port=s.getsockname()[1]; s.close()
        cmd=[str(self.openocd),'-s',str(self.scripts),'-f','interface/cmsis-dap.cfg','-c',f'adapter serial {self.serial}',
             '-c','transport select swd','-f','target/stm32h7x.cfg','-c','gdb port disabled','-c','tcl port disabled',
             '-c',f'telnet port {port}','-c','init']
        self.proc=subprocess.Popen(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        dl=time.time()+5
        while time.time()<dl:
            if self.proc.poll() is not None: raise RuntimeError('OpenOCD 启动失败: '+self.proc.stdout.read()[-800:])
            try: self.sock=socket.create_connection(('127.0.0.1',port),timeout=1); break
            except OSError: time.sleep(0.05)
        if not self.sock: raise RuntimeError('OpenOCD telnet 超时')
        self.sock.settimeout(5.0); self._prompt()
        mb=self.read()
        if mb['magic']!=MAGIC: self.close(); raise RuntimeError(f'g_pitch magic=0x{mb["magic"]:08x}，固件不匹配')
        self.seq=mb['cmd_seq']
        return self
    def __exit__(self,*a): self.close()
    def close(self):
        if self.sock:
            try: self.sock.close()
            except Exception: pass
            self.sock=None
        if self.proc:
            try: self.proc.kill(); self.proc.wait(timeout=1)
            except Exception: pass
            self.proc=None
    def _prompt(self):
        data=b''
        while b'> ' not in data and b'\x1a' not in data:
            c=self.sock.recv(4096)
            if not c: break
            data+=c
        return data.decode('utf-8','replace')
    def cmd(self,text):
        self.sock.sendall((text+'\n').encode()); out=self._prompt()
        if 'Error' in out: raise RuntimeError(f'OpenOCD命令失败 {text}: {out.strip()}')
        return out
    def write32(self,idx,val): self.cmd(f'mww 0x{self.addr+idx*4:08x} 0x{val & 0xffffffff:08x}')
    def read_words(self):
        out=self.cmd(f'mdw 0x{self.addr:08x} {WORDS}'); vals=[]
        for l in out.splitlines():
            m=re.search(r'0x[0-9a-fA-F]+:\s*(.*)',l)
            if m:
                for tok in m.group(1).split():
                    if re.fullmatch(r'[0-9a-fA-F]{8}',tok): vals.append(int(tok,16))
        if len(vals)<WORDS: raise RuntimeError('mdw 读取邮箱失败')
        return vals[:WORDS]
    def read(self):
        vals=self.read_words()
        d=dict(zip(FIELDS,[v-0x100000000 if v>=0x80000000 else v for v in vals]))
        d['magic']=vals[0]; return d
    def send_cmd(self,name,a0=0,a1=0,wait=0.8):
        self.write32(IDX['arg0'],a0); self.write32(IDX['arg1'],a1)
        self.seq=(self.seq+1)&0xffffffff
        self.write32(IDX['cmd'],CMDS[name]); self.write32(IDX['cmd_seq'],self.seq)
        t=time.time()
        while time.time()-t<wait:
            m=self.read()
            if m['cmd_ack_seq']==self.seq and m['cmd']==0: return m
            time.sleep(0.03)
        return self.read()

def fmt(mb):
    st=STATES.get(mb['state'],mb['state']); ft=FAULTS.get(mb['fault'],mb['fault']); md=MODES.get(mb['mode'],mb['mode'])
    return (f"build={'READONLY' if mb['readonly'] else 'CONTROL'} state={st} fault={ft} mode={md}/{int(mb['mode_confirmed'])} "
            f"enabled={int(mb['enabled'])} out={mb['out_cmd']}\n"
            f"pitch: angle={mb['pitch_angle_mrad']/1000.0:.5f}rad ({mb['pitch_angle_mrad']/1000.0*180/3.141592653589793:.2f}deg) "
            f"raw={mb['pitch_raw']} rpm={mb['pitch_rpm']} cur={mb['pitch_current']} T={mb['pitch_temp_c']} age={mb['pitch_age_ms']}ms "
            f"frames={mb['pitch_frames']} bad={mb['pitch_bad']}\n"
            f"cal: zero_valid={int(mb['pitch_zero_valid'])} limits_valid={int(mb['limits_valid'])} "
            f"low_rec={int(mb['low_recorded'])} high_rec={int(mb['high_recorded'])} "
            f"low={mb['angle_min_mrad']/1000.0:.5f}rad ({mb['angle_min_mrad']/1000.0*180/3.141592653589793:.2f}deg) "
            f"high={mb['angle_max_mrad']/1000.0:.5f}rad ({mb['angle_max_mrad']/1000.0*180/3.141592653589793:.2f}deg) "
            f"target={mb['target_mrad']/1000.0:.5f}rad vref={mb['vel_ref_mradps']/1000.0:.4f}rad/s\n"
            f"lock: raw={mb['lock_raw']} rpm={mb['lock_rpm']} cur={mb['lock_current']} T={mb['lock_temp_c']} age={mb['lock_age_ms']}ms frames={mb['lock_frames']}\n"
            f"imu: ready={mb['imu_ready']} cal={mb['imu_calibrated']} valid={mb['imu_valid']} id={mb['imu_acc_id']}/{mb['imu_gyro_id']} "
            f"pitch={mb['imu_pitch_mrad']/1000.0*180/3.141592653589793:.2f}deg roll={mb['imu_roll_mrad']/1000.0*180/3.141592653589793:.2f}deg "
            f"accZ={mb['imu_accel_z_mg']}mg samples={mb['imu_samples']} err={mb['imu_errors']}\n"
            f"gains: vel_kp={mb['vel_kp_milli']/1000.0} vel_ki={mb['vel_ki_milli']/1000.0} vel_kff={mb['vel_kff_milli']/1000.0} vel_limit={mb['vel_limit_mrad']/1000.0}rad/s out_limit={mb['out_limit_raw']} vel_open={mb['velocity_open']} vel_target={mb['target_vel_mradps']/1000.0}rad/s\n"
            f"cal_save: ok={mb['cal_save_ok']} count={mb['cal_save_count']} loaded={mb['cal_load_ok']}\n"
            f"tx: frames={mb['tx_frames']} ok={mb['tx_ok']} fail={mb['tx_fail']} last_id=0x{mb['tx_last_id']:x} rx={mb['rx_frames']}")

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--elf', default=str(Path(__file__).resolve().parent.parent/'.pio/build/pitch_readonly/firmware.elf'))
    ap.add_argument('--dap', default='305410062834')
    ap.add_argument('--status', action='store_true')
    ap.add_argument('--watch', type=float, metavar='SEC')
    ap.add_argument('--capture-zero', action='store_true')
    ap.add_argument('--record-low', action='store_true')
    ap.add_argument('--record-high', action='store_true')
    ap.add_argument('--set-mode', choices=['unknown','voltage','current'])
    ap.add_argument('--enable', action='store_true'); ap.add_argument('--disable', action='store_true')
    ap.add_argument('--estop', action='store_true'); ap.add_argument('--reset-fault', action='store_true')
    ap.add_argument('--set-target-deg', type=float)
    ap.add_argument('--direction', type=int, choices=[1,-1])
    ap.add_argument('--set-param', nargs=2, metavar=('NAME','VALUE'))
    ap.add_argument('--set-limits-deg', nargs=2, type=float, metavar=('LOW','HIGH'))
    ap.add_argument('--vel-open', choices=['on','off'])
    ap.add_argument('--vel-deg-s', type=float)
    ap.add_argument('--run-vel-deg-s', type=float)
    ap.add_argument('--seconds', type=float, default=2.0)
    args=ap.parse_args()
    with Link(args.elf,args.dap) as L:
        if args.capture_zero:
            m=L.send_cmd('capture_zero'); print('capture_zero ack:',fmt(m)); return
        if args.record_low:
            m=L.send_cmd('record_low'); print('record_low ack:',fmt(m)); return
        if args.record_high:
            m=L.send_cmd('record_high'); print('record_high ack:',fmt(m)); return
        if args.direction is not None:
            m=L.send_cmd('set_dir',args.direction,CMD_MAGIC); print('set_dir ack:',fmt(m)); return
        if args.set_mode:
            mode={'unknown':0,'voltage':1,'current':2}[args.set_mode]
            m=L.send_cmd('set_mode',mode,CMD_MAGIC); print('set_mode ack:',fmt(m)); return
        if args.set_limits_deg:
            lo=int(round(args.set_limits_deg[0]*3.141592653589793/180.0*1000.0))
            hi=int(round(args.set_limits_deg[1]*3.141592653589793/180.0*1000.0))
            m=L.send_cmd('set_limits_mrad',lo & 0xffffffff,hi & 0xffffffff); print('set_limits:',fmt(m)); return
        if args.set_param:
            ids={'vel_kp':0,'vel_ki':1,'vel_kff':2,'angle_kp':3,'angle_kd':4,'angle_ki':5,'vel_limit':6,'out_limit':7,'angle_i_limit':8}
            if args.set_param[0] not in ids: raise SystemExit('param name: '+','.join(ids))
            val=float(args.set_param[1])
            raw=int(round(val*1000.0)) if ids[args.set_param[0]]!=7 else int(round(val))
            m=L.send_cmd('set_gain',ids[args.set_param[0]],raw); print('set_param:',fmt(m)); return
        if args.vel_open:
            mrad=int(round((args.vel_deg_s or 0.0)*3.141592653589793/180.0*1000.0))
            print('vel_open:',fmt(L.send_cmd('set_vel_open',1 if args.vel_open=='on' else 0,mrad))); return
        if args.run_vel_deg_s is not None:
            mrad=int(round(args.run_vel_deg_s*3.141592653589793/180.0*1000.0))
            print('open/target:',fmt(L.send_cmd('set_vel_open',1,mrad)))
            hb=(L.read()['hb_seq']+1)&0xffffffff
            L.write32(IDX['hb_seq'],hb); time.sleep(0.05)
            print('enable:',fmt(L.send_cmd('enable')))
            hb=(L.read()['hb_seq']+1)&0xffffffff
            t=time.time(); last=0
            while time.time()-t<args.seconds:
                hb=(hb+1)&0xffffffff
                L.write32(IDX['hb_seq'],hb)
                if time.time()-last>=0.2:
                    last=time.time(); m=L.read()
                    print(f"{time.time()-t:.2f}s vel_cmd={args.run_vel_deg_s:.2f}deg/s vel={m['pitch_vel_mradps']/1000.0*180/3.141592653589793:.2f}deg/s angle={m['pitch_angle_mrad']/1000.0*180/3.141592653589793:.2f}deg out={m['out_cmd']} T={m['pitch_temp_c']} fault={FAULTS.get(m['fault'],m['fault'])}",flush=True)
                time.sleep(0.1)
            print('disable:',fmt(L.send_cmd('disable')))
            return
        if args.vel_deg_s is not None and not args.vel_open:
            mrad=int(round(args.vel_deg_s*3.141592653589793/180.0*1000.0))
            print('vel_target:',fmt(L.send_cmd('set_vel_target',mrad,0))); return
        if args.enable: print('enable:',fmt(L.send_cmd('enable'))); return
        if args.disable: print('disable:',fmt(L.send_cmd('disable'))); return
        if args.estop: print('estop:',fmt(L.send_cmd('estop'))); return
        if args.reset_fault: print('reset_fault:',fmt(L.send_cmd('reset_fault'))); return
        if args.set_target_deg is not None:
            mrad=int(round(args.set_target_deg*3.141592653589793/180.0*1000.0))
            print('set_target:',fmt(L.send_cmd('set_target',mrad,0))); return
        if args.watch:
            t=time.time()
            while time.time()-t<args.watch:
                m=L.read(); print(time.strftime('%H:%M:%S'),fmt(m).split('\n')[1]); sys.stdout.flush(); time.sleep(0.2)
            return
        print(fmt(L.read()))
if __name__=='__main__':
    try: main()
    except Exception as e: print('ERROR:',e); sys.exit(1)
