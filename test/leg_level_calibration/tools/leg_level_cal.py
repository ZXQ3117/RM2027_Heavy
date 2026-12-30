#!/usr/bin/env python3
"""TASK-024 MC02 无气弹簧车身水平零位标定 —— 只读采集与统计工具。

串口读取 leg_level_calibration 固件的流式输出：
  #LLC,<magic>,READONLY,...                固件只读标识
  LLC,<seq>,<L/R>,<t_us>,<raw>,<vel_raw>,<tq_raw>,<status>,<tmos>,<trotor>,<lat_us>
  #STA,<t_us>,<qL>,<qR>,<other_tx>,<rxL>,<rxR>,<toL>,<toR>,<txfail>,<txdone>,<wrong>,<unsol>,<uart_drops>,<rx_frames>

用法：
  leg_level_cal.py --monitor
  leg_level_cal.py --groups 3 --seconds 2.0 --csv out.csv --json out.json
  leg_level_cal.py --groups 3 --seconds 2.0 --between-enter --csv out.csv --json out.json
"""
import argparse, json, math, statistics, sys, time
from datetime import datetime
from pathlib import Path

try:
    import serial
except Exception:  # pragma: no cover
    serial = None

# ---- TASK-024 判据 ----
MIN_RATE_HZ = 25.0            # 每侧 ≥25 Hz
MAX_ABS_VEL_RADPS = 0.05      # 静止 |速度| ≤0.05 rad/s
MAX_GROUP_P2P_COUNTS = 23     # 组内原始码峰峰 ≤23（约 0.50°）
MAX_MEDIAN_DIFF_COUNTS = 23   # 组间中位数差 ≤23
STATUS_DISABLED = 0           # 驱动必须失能
MAX_LATENCY_US = 30000        # 应答时延上限（固件单事务超时）

STATUS_NAMES = {0: 'DISABLED', 1: 'ENABLED', 2: 'OVER_VOLT', 3: 'UNDER_VOLT',
                4: 'OVER_CURRENT', 5: 'MOS_OVER_TEMP', 6: 'MOTOR_OVER_TEMP',
                7: 'COMM_LOST', 8: 'OVERLOAD', 9: 'UNKNOWN'}

# ---- 与固件/C 板一致的换算 ----
def raw_to_rad(raw: int) -> float:
    return ((2.0 * raw / 65535.0) - 1.0) * 12.5

def vel_to_radps(raw: int) -> float:
    return ((2.0 * raw / 4095.0) - 1.0) * 10.0

def tq_to_nm(raw: int) -> float:
    return ((2.0 * (raw & 0x0fff) / 4095.0) - 1.0) * 28.0

def median(vals):
    return statistics.median(vals) if vals else None

def round_half_up(x: float) -> int:
    return int(math.floor(x + 0.5))

def parse_llc_line(line: str):
    p = line.strip().split(',')
    if len(p) != 11 or p[0] != 'LLC':
        return None
    try:
        seq = int(p[1]); side = p[2]; t_us = int(p[3]); raw = int(p[4])
        vel = int(p[5]); tq = int(p[6]); status = int(p[7]); tmos = int(p[8])
        trotor = int(p[9]); lat = int(p[10])
    except ValueError:
        return None
    if side not in ('L', 'R'):
        return None
    if not (0 <= raw <= 65535 and 0 <= vel <= 4095 and 0 <= status <= 15):
        return None
    return {'seq': seq, 'side': side, 't_us': t_us, 'raw': raw, 'vel_raw': vel,
            'tq_raw': tq, 'status': status, 'tmos': tmos, 'trotor': trotor,
            'lat_us': lat, 'pos_rad': raw_to_rad(raw),
            'vel_radps': vel_to_radps(vel), 'torque_nm': tq_to_nm(tq),
            'vel_mid': vel - 2048}

STA_KEYS = ['t_us', 'q_left', 'q_right', 'other_tx', 'rx_left', 'rx_right',
            'to_left', 'to_right', 'tx_fail', 'tx_done', 'wrong_dev',
            'unsolicited', 'uart_drops', 'rx_frames']

def parse_sta_line(line: str):
    p = line.strip().split(',')
    if len(p) != 1 + len(STA_KEYS) or p[0] != '#STA':
        return None
    try:
        vals = [int(x) for x in p[1:]]
    except ValueError:
        return None
    return dict(zip(STA_KEYS, vals))

def summarize_side(samples, seconds):
    n = len(samples)
    raws = [s['raw'] for s in samples]
    vels = [s['vel_radps'] for s in samples]
    tqs = [s['torque_nm'] for s in samples]
    pos = [s['pos_rad'] for s in samples]
    lat = [s['lat_us'] for s in samples]
    statuses = sorted(set(s['status'] for s in samples))
    temps = [max(s['tmos'], s['trotor']) for s in samples]
    return {
        'n': n, 'rate_hz': n / seconds if seconds > 0 else 0.0,
        'raw_median': median(raws), 'raw_min': min(raws) if raws else None,
        'raw_max': max(raws) if raws else None,
        'raw_ptp': (max(raws) - min(raws)) if raws else None,
        'pos_median_rad': median(pos),
        'vel_median_radps': median(vels),
        'vel_min_radps': min(vels) if vels else None,
        'vel_max_radps': max(vels) if vels else None,
        'vel_max_abs_radps': max(abs(v) for v in vels) if vels else None,
        'torque_median_nm': median(tqs),
        'torque_min_nm': min(tqs) if tqs else None,
        'torque_max_nm': max(tqs) if tqs else None,
        'temp_max_c': max(temps) if temps else None,
        'status_set': statuses,
        'latency_median_us': median(lat), 'latency_max_us': max(lat) if lat else None,
        't_first_us': samples[0]['t_us'] if samples else None,
        't_last_us': samples[-1]['t_us'] if samples else None,
    }

def group_checks(gl, gr, seconds):
    checks = {}
    for name, g in (('left', gl), ('right', gr)):
        checks[f'{name}_rate_ok'] = g['n'] > 0 and g['rate_hz'] >= MIN_RATE_HZ
        checks[f'{name}_status_disabled'] = g['status_set'] == [STATUS_DISABLED]
        checks[f'{name}_vel_ok'] = (g['vel_max_abs_radps'] is not None and
                                    g['vel_max_abs_radps'] <= MAX_ABS_VEL_RADPS)
        checks[f'{name}_ptp_ok'] = g['raw_ptp'] is not None and g['raw_ptp'] <= MAX_GROUP_P2P_COUNTS
        checks[f'{name}_latency_ok'] = (g['latency_max_us'] is not None and
                                        g['latency_max_us'] <= MAX_LATENCY_US)
    checks['pass'] = all(checks.values())
    return checks

def analyze_groups(samples, groups, seconds):
    """samples 已按捕获顺序含 'group' 字段。返回统计与分析 dict（不含 host metadata）。"""
    out_groups = []
    med = {'L': [], 'R': []}
    for gno in range(1, groups + 1):
        gs = [s for s in samples if s.get('group') == gno]
        ls = [s for s in gs if s['side'] == 'L']
        rs = [s for s in gs if s['side'] == 'R']
        gl = summarize_side(ls, seconds)
        gr = summarize_side(rs, seconds)
        chk = group_checks(gl, gr, seconds)
        out_groups.append({'group': gno, 'left': gl, 'right': gr,
                           'checks': chk, 'pass': chk['pass']})
        if gl['raw_median'] is not None: med['L'].append(gl['raw_median'])
        if gr['raw_median'] is not None: med['R'].append(gr['raw_median'])
    between = {}
    for side, arr in med.items():
        if len(arr) >= 2:
            between[side] = max(arr) - min(arr)
        else:
            between[side] = None
    overall = {
        'groups_complete': len(out_groups) == groups and all(g['left']['n'] > 0 and g['right']['n'] > 0 for g in out_groups),
        'between_group_median_diff_counts': {'left': between['L'], 'right': between['R']},
        'between_group_ok': (between['L'] is not None and between['R'] is not None and
                             between['L'] <= MAX_MEDIAN_DIFF_COUNTS and
                             between['R'] <= MAX_MEDIAN_DIFF_COUNTS),
    }
    overall['pass'] = all(g['pass'] for g in out_groups) and overall['groups_complete'] and overall['between_group_ok']
    home_l = home_r = None
    home_l_rad = home_r_rad = None
    if overall['pass']:
        hl = round_half_up(median([s['raw'] for s in samples if s['side'] == 'L']))
        hr = round_half_up(median([s['raw'] for s in samples if s['side'] == 'R']))
        home_l, home_r = hl, hr
        home_l_rad = raw_to_rad(hl)
        home_r_rad = raw_to_rad(hr)
    return {
        'criteria': {
            'min_rate_hz_per_side': MIN_RATE_HZ,
            'max_abs_vel_radps': MAX_ABS_VEL_RADPS,
            'max_group_p2p_counts': MAX_GROUP_P2P_COUNTS,
            'max_group_median_diff_counts': MAX_MEDIAN_DIFF_COUNTS,
            'status_required_disabled': STATUS_DISABLED,
            'max_latency_us': MAX_LATENCY_US,
            'group_seconds': seconds,
            'groups': groups,
        },
        'groups': out_groups,
        'overall': overall,
        'home_left_raw': home_l,
        'home_right_raw': home_r,
        'home_left_rad': home_l_rad,
        'home_right_rad': home_r_rad,
    }

class LineReader:
    def __init__(self, ser):
        self.ser = ser
        self.buf = b''
    def readline(self, deadline):
        while b'\n' not in self.buf:
            remain = deadline - time.monotonic()
            if remain <= 0:
                return None
            chunk = self.ser.read(min(256, max(1, getattr(self.ser, 'in_waiting', 0) or 256)))
            if chunk:
                self.buf += chunk
            else:
                time.sleep(0.002)
        line, self.buf = self.buf.split(b'\n', 1)
        return line.decode('ascii', 'replace').strip('\r')

def monitor(port, baud):
    if serial is None:
        raise SystemExit('缺少 pyserial')
    with serial.Serial(port, baud, timeout=0.05) as ser:
        rd = LineReader(ser)
        print(f'# monitor {port} @ {baud} 8N1; Ctrl-C 退出')
        while True:
            line = rd.readline(time.monotonic() + 0.5)
            if line is None:
                continue
            if line.startswith('#LLC') or line.startswith('#STA'):
                print(line)
            else:
                s = parse_llc_line(line)
                if not s:
                    continue
                side = 'L(ID4)' if s['side'] == 'L' else 'R(ID3)'
                # unwrap 16-bit raw to signed rad and 12-bit vel/tq for display
                print(f"{side} seq={s['seq']} t={s['t_us']} raw={s['raw']} "
                      f"pos={s['pos_rad']:+.4f}rad vel={s['vel_radps']:+.4f}rad/s "
                      f"tq={s['torque_nm']:+.3f}Nm st={s['status']} "
                      f"Tmos={s['tmos']} Trot={s['trotor']} lat={s['lat_us']}us")

def capture(args):
    if serial is None:
        raise SystemExit('缺少 pyserial')
    all_samples = []
    last_seq = {'L': None, 'R': None}
    dup_rejects = 0
    banner = None
    last_sta = None
    with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
        rd = LineReader(ser)
        # 先读一小段以获取 banner / 统计
        t_boot = time.monotonic() + 0.5
        while time.monotonic() < t_boot:
            line = rd.readline(time.monotonic() + 0.05)
            if line is None:
                continue
            if line.startswith('#LLC'):
                banner = line
        for gno in range(1, args.groups + 1):
            if gno > 1 and args.between_enter:
                try:
                    input(f'\n第 {gno-1} 组已采完；调整/静止后按 Enter 采第 {gno} 组...')
                except EOFError:
                    pass
                ser.reset_input_buffer()
                rd.buf = b''
            t0 = time.monotonic()
            t_end = t0 + args.seconds
            print(f'capture group {gno}/{args.groups} {args.seconds:.2f}s ...', flush=True)
            while True:
                line = rd.readline(t_end)
                if line is None:
                    break
                if line.startswith('#LLC'):
                    banner = line
                    continue
                if line.startswith('#STA'):
                    st = parse_sta_line(line)
                    if st: last_sta = st
                    continue
                s = parse_llc_line(line)
                if not s:
                    continue
                s['recv_mono'] = time.monotonic()
                s['recv_unix'] = time.time()
                ls = last_seq[s['side']]
                if ls is not None and s['seq'] <= ls:
                    dup_rejects += 1
                    continue
                last_seq[s['side']] = s['seq']
                s['group'] = gno
                all_samples.append(s)
            print(f'  group {gno}: {sum(1 for s in all_samples if s["group"]==gno)} samples', flush=True)
    return all_samples, {'banner': banner, 'final_sta': last_sta,
                         'duplicate_rejects': dup_rejects}

def write_csv(path, samples):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    cols = ['group', 'recv_unix', 'recv_mono', 't_us', 'side', 'seq', 'raw',
            'vel_raw', 'tq_raw', 'status', 'tmos', 'trotor', 'lat_us',
            'pos_rad', 'vel_radps', 'torque_nm']
    with open(path, 'w', encoding='utf-8') as f:
        f.write(','.join(cols) + '\n')
        for s in samples:
            row = [s.get(c, '') for c in cols]
            f.write(','.join(str(x) for x in row) + '\n')

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--monitor', action='store_true')
    ap.add_argument('--groups', type=int, default=3)
    ap.add_argument('--seconds', type=float, default=2.0)
    ap.add_argument('--between-enter', action='store_true',
                    help='组间等待 Enter，便于手动扰动/重新落地后采下一组')
    ap.add_argument('--csv', type=Path)
    ap.add_argument('--json', type=Path)
    # 现场测量记录（可选）
    ap.add_argument('--pitch-deg', type=float)
    ap.add_argument('--roll-deg', type=float)
    ap.add_argument('--instrument', default='')
    ap.add_argument('--support', default='')
    ap.add_argument('--load-note', default='')
    ap.add_argument('--note', action='append', default=[])
    ap.add_argument('--firmware-sha', default='')
    a = ap.parse_args()

    if a.monitor:
        monitor(a.port, a.baud)
        return
    samples, meta = capture(a)
    analysis = analyze_groups(samples, a.groups, a.seconds)
    final = meta['final_sta'] or {}
    readonly_proof = {
        'banner': meta['banner'],
        'other_tx': final.get('other_tx'),
        'queries_left': final.get('q_left'),
        'queries_right': final.get('q_right'),
        'tx_fail': final.get('tx_fail'),
        'timeouts_left': final.get('to_left'),
        'timeouts_right': final.get('to_right'),
        'unsolicited': final.get('unsolicited'),
        'wrong_dev': final.get('wrong_dev'),
        'only_0xCC_status_queries': (final.get('other_tx') == 0 and
                                     final.get('q_left', 0) > 0 and
                                     final.get('q_right', 0) > 0),
    }
    result = {
        'task': 'TASK-024',
        'captured_at': datetime.now().isoformat(timespec='seconds'),
        'port': a.port, 'baud': a.baud,
        'firmware_sha256': a.firmware_sha,
        'firmware_banner': meta['banner'],
        'physical_measurement': {
            'pitch_deg': a.pitch_deg, 'roll_deg': a.roll_deg,
            'instrument': a.instrument, 'support': a.support,
            'load_note': a.load_note, 'notes': a.note,
        },
        'analysis': analysis,
        'readonly_proof': readonly_proof,
        'final_sta': final,
        'duplicate_rejects': meta['duplicate_rejects'],
    }
    if a.csv:
        write_csv(a.csv, samples)
    if a.json:
        a.json.parent.mkdir(parents=True, exist_ok=True)
        a.json.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(result['analysis'], ensure_ascii=False, indent=2))
    print('readonly_proof:', json.dumps(readonly_proof, ensure_ascii=False))
    ok = analysis['overall']['pass'] and readonly_proof['only_0xCC_status_queries']
    if ok:
        print(f"PASS home_left_raw={analysis['home_left_raw']} home_right_raw={analysis['home_right_raw']} "
              f"left_rad={analysis['home_left_rad']:+.5f} right_rad={analysis['home_right_rad']:+.5f}")
        if a.json:
            r = json.loads(a.json.read_text(encoding='utf-8'))
            r['confirmed_home'] = {'left_raw': analysis['home_left_raw'],
                                   'right_raw': analysis['home_right_raw']}
            a.json.write_text(json.dumps(r, ensure_ascii=False, indent=2), encoding='utf-8')
        sys.exit(0)
    print('FAIL: 未满足水平零位标定条件，查看 groups/checks 与 readonly_proof')
    if a.json:
        r = json.loads(a.json.read_text(encoding='utf-8'))
        r['confirmed_home'] = None
        a.json.write_text(json.dumps(r, ensure_ascii=False, indent=2), encoding='utf-8')
    sys.exit(2)

if __name__ == '__main__':
    main()
