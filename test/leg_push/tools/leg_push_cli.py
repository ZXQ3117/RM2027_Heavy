#!/usr/bin/env python3
"""TASK-025 leg_push 串口 CLI：选档、限矩、开始/停止/急停/复位、状态与 CSV 导出。"""
import argparse, csv, re, sys, time
from datetime import datetime

LP_FIELDS = ['state','fault','end_reason','gear','torque_limit','xL','xR','xref','vref',
             'vL','vR','tcmdL','tcmdR','tfbL','tfbR','rawL','rawR','tmosL','trotL',
             'tmosR','trotR','wheel_state','wheel_fault','theta_0','theta_1','theta_2',
             'theta_3','out0','out1','disable_mask','ack_mask','leg_st0','leg_st1','lp_tx_done','lp_tx_fail',
             'c1_tx_done','c1_tx_fail','uptime_us']
LP_HEADER = ['recv_t'] + LP_FIELDS

def parse_lp(line):
    p = line.strip().split(',')
    if len(p) != 1 + len(LP_FIELDS) or p[0] != 'LP':
        return None
    return dict(zip(LP_FIELDS, p[1:]))

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--gear', type=int, choices=[1,2,3,4,5,6,7,8])
    ap.add_argument('--torque', type=float, help='目标限矩 N·m/侧（1.0–20.0，0.5步进）')
    ap.add_argument('--start', action='store_true')
    ap.add_argument('--stop', action='store_true')
    ap.add_argument('--estop', action='store_true')
    ap.add_argument('--reset', action='store_true')
    ap.add_argument('--status', action='store_true')
    ap.add_argument('--monitor', action='store_true')
    ap.add_argument('--seconds', type=float, default=15.0)
    ap.add_argument('--csv')
    a = ap.parse_args()
    try:
        import serial
    except Exception:
        raise SystemExit('需要 pyserial')
    ser = serial.Serial(a.port, a.baud, timeout=0.05)
    buf = b''
    rows = []
    def pump(deadline):
        nonlocal buf
        while time.monotonic() < deadline:
            d = ser.read(512)
            if not d:
                continue
            buf += d
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                line = raw.decode('ascii', 'replace').strip('\r')
                s = parse_lp(line)
                if s:
                    s['recv_t'] = f'{time.time():.3f}'
                    rows.append(s)
                    print(line)
                elif line.startswith('#'):
                    print(line)
    try:
        # 默认 8.5 N·m；固件 +/- 每次 0.5
        if a.torque is not None:
            n = int(round((a.torque - 8.5) / 0.5))
            if n:
                ser.write((b'+' if n > 0 else b'-') * abs(n))
        if a.gear:
            ser.write(str(a.gear).encode())
        cmd = 'e' if a.estop else ('x' if a.stop else ('r' if a.reset else ('s' if a.start else None)))
        if cmd:
            ser.write(cmd.encode())
        if a.status:
            ser.write(b'?')
        if a.monitor or a.start or cmd or a.status or a.torque is not None or a.gear:
            if a.monitor:
                while True: pump(time.monotonic() + 0.2)
            elif a.start:
                t_end = time.monotonic() + a.seconds
                done_at = None
                while time.monotonic() < t_end:
                    pump(min(time.monotonic() + 0.2, t_end))
                    if rows:
                        st = rows[-1]['state']
                        if st in ('DONE', 'FAULT'):
                            if done_at is None: done_at = time.monotonic()
                            elif time.monotonic() - done_at > 1.5: break
            else:
                pump(time.monotonic() + 1.0)
    finally:
        ser.close()
    if a.csv:
        with open(a.csv, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=LP_HEADER, extrasaction='ignore')
            w.writeheader()
            for r in rows: w.writerow(r)
        print(f'# saved {len(rows)} rows -> {a.csv}')

if __name__ == '__main__':
    main()
