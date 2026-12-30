#!/usr/bin/env python3
"""TASK-026 track_drive 串口 CLI：单/双侧、方向、速度档(0.2/0.45/0.75/1/1.5/2/3 rad/s)、限矩、启停/急停、CSV 导出。"""
import argparse, csv, json, sys, time
FIELDS=['state','fault','end','side_mask','dir','speed_idx','speed_tier','torque_limit',
        'refL','refR','omL','omR','tcmdL','tcmdR','tfbL','tfbR','stL','stR','tmosL','trotL',
        'tmosR','trotR','rawL','rawR','thetaL','thetaR','odomL','odomR','sync','derate',
        'disable_mask','ack_mask','wheel_state','wheel_fault','wtheta2','wtheta3','wout2',
        'wout3','lp_tx_done','lp_tx_fail','c1_tx_done','c1_tx_fail','uptime_us']
TIERS=[0.20,0.45,0.75,1.0,1.5,2.0,3.0]
HR_FIELDS=['t_us','state','fault','refL','refR','omL','omR','omfL','omfR','tcmdL','tcmdR','tfbL','tfbR','rawL','rawR','thetaL','thetaR','sync','derate','wheel_state','wheel_fault','wout2','wout3','disable_mask','ack_mask']
HR_HEADER=['recv_t']+HR_FIELDS
HEADER=['recv_t']+FIELDS
def parse_td(line):
    p=line.strip().split(',')
    if len(p)!=1+len(FIELDS) or p[0]!='TD': return None
    return dict(zip(FIELDS,p[1:]))
def parse_hr(line):
    p=line.strip().split(',')
    if len(p)!=1+len(HR_FIELDS) or p[0]!='HR': return None
    return dict(zip(HR_FIELDS,p[1:]))
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port',default='/dev/ttyACM0'); ap.add_argument('--baud',type=int,default=115200)
    ap.add_argument('--side',choices=['L','R','B'])
    ap.add_argument('--dir',choices=['fwd','rev'])
    ap.add_argument('--speed',type=float)
    ap.add_argument('--torque',type=float)
    ap.add_argument('--start',action='store_true'); ap.add_argument('--stop',action='store_true')
    ap.add_argument('--estop',action='store_true'); ap.add_argument('--reset',action='store_true')
    ap.add_argument('--status',action='store_true'); ap.add_argument('--monitor',action='store_true')
    ap.add_argument('--hires',action='store_true'); ap.add_argument('--auto-stop',action='store_true')
    ap.add_argument('--seconds',type=float,default=10.0); ap.add_argument('--csv'); ap.add_argument('--hr-csv')
    a=ap.parse_args()
    try: import serial
    except Exception: raise SystemExit('need pyserial')
    ser=serial.Serial(a.port,a.baud,timeout=0.05); buf=b''; rows=[]; hr_rows=[]
    def pump(deadline):
        nonlocal buf
        while time.monotonic()<deadline:
            d=ser.read(512)
            if not d: continue
            buf+=d
            while b'\n' in buf:
                raw,buf=buf.split(b'\n',1); line=raw.decode('ascii','replace').strip('\r')
                s=parse_td(line)
                if s:
                    s['recv_t']=f'{time.time():.3f}'; rows.append(s); print(line)
                elif line.startswith('HR,'):
                    h=parse_hr(line)
                    if h:
                        h['recv_t']=f'{time.time():.3f}'; hr_rows.append(h)
                elif line.startswith('#'): print(line)
    try:
        if a.hires: ser.write(b'h')
        if a.side: ser.write(a.side.encode())
        if a.dir: ser.write((b'F' if a.dir=='fwd' else b'V'))
        if a.speed is not None:
            idx=min(range(len(TIERS)),key=lambda i:abs(TIERS[i]-a.speed))
            if abs(TIERS[idx]-a.speed)>1e-6: raise SystemExit(f'speed must be one of {TIERS}')
            ser.write(str(idx+1).encode())
        if a.torque is not None:
            if not (0.1-1e-6<=a.torque<=2.0+1e-6): raise SystemExit('torque 0.1..2.0')
            n=int(round((a.torque-0.1)/0.1))
            ser.write(b'-'*25); ser.write(b'+'*n)
        cmd='e' if a.estop else ('x' if a.stop else ('z' if a.reset else ('s' if a.start else None)))
        if cmd: ser.write(cmd.encode())
        if a.status: ser.write(b'?')
        if a.monitor:
            while True: pump(time.monotonic()+0.2)
        elif a.start:
            t_end=time.monotonic()+a.seconds; done_at=None
            if a.auto_stop:
                pump(t_end)
                ser.write(b'x')
                t_end=time.monotonic()+8.0
                while time.monotonic()<t_end:
                    pump(min(time.monotonic()+0.2,t_end))
                    if rows and rows[-1]['state'] in ('DONE','FAULT'):
                        if done_at is None: done_at=time.monotonic()
                        elif time.monotonic()-done_at>0.8: break
                if a.hires: ser.write(b'h')
            else:
                while time.monotonic()<t_end:
                    pump(min(time.monotonic()+0.2,t_end))
                    if rows and rows[-1]['state'] in ('DONE','FAULT'):
                        if done_at is None: done_at=time.monotonic()
                        elif time.monotonic()-done_at>1.0: break
        elif cmd or a.status or a.side or a.dir or a.speed is not None or a.torque is not None:
            pump(time.monotonic()+1.0)
    finally:
        ser.close()
    if a.csv:
        with open(a.csv,'w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=HEADER,extrasaction='ignore'); w.writeheader()
            for r in rows: w.writerow(r)
        print(f'# saved {len(rows)} rows -> {a.csv}')
    if a.hr_csv:
        with open(a.hr_csv,'w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=HR_HEADER,extrasaction='ignore'); w.writeheader()
            for r in hr_rows: w.writerow(r)
        print(f'# saved {len(hr_rows)} HR rows -> {a.hr_csv}')
if __name__=='__main__': main()
