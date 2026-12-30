#!/usr/bin/env python3
"""重装双后腿气弹簧压缩专项日志解码/摘要。

支持两类输入：
  1) USART1 采集的文本（含 LNS_HEADER / LSC / LNS_EVT / LNS_RESULT 行）；
  2) 从调试器导出的 LnsRecord SRAM 二进制（lns_record 符号，104,564 字节（记录格式 v1，每拍 48 字节））。
只做离线分析，不连接任何设备。
"""
import argparse
import re
import struct
import sys
from pathlib import Path

STAGES = ['BOOT', 'PREFLIGHT', 'ENABLE_CAPTURE', 'WAIT_RUN', 'PRELOAD', 'EXTEND',
          'HOLD', 'LOWER', 'SETTLE', 'DISABLING', 'DONE', 'FAULT']
REASONS = ['OK', 'CONFIG', 'SITE', 'REGISTER', 'TIMEOUT_REG', 'POLL', 'WHEELS', 'BUS',
           'BUS_OFF', 'FIFO', 'PROTOCOL', 'UNEXPECTED_FRAME', 'LINK_TIMEOUT', 'REPLY',
           'TX', 'RADIO_LOST', 'SA_DOWN', 'STICK', 'GEAR_CHANGE', 'RADIO_EVENT',
           'DM_FAULT', 'DM_STATE', 'FEEDBACK', 'JUMP', 'SPEED', 'LIMIT', 'REVERSE',
           'SKEW', 'FOLLOW', 'STALL', 'TORQUE', 'OVERLOAD', 'TEMP_STOP', 'VOLTAGE',
           'DRIFT', 'HOLD_LOST', 'PHASE_TIMEOUT', 'TOTAL_TIMEOUT', 'PAUSE_TIMEOUT',
           'WAIT_TIMEOUT', 'STOP_UNCONFIRMED', 'STOP_NOT_QUIET', 'GEAR', 'INTERNAL',
           'HIGH_TORQUE', 'POWER_LIMIT', 'POWER_INVALID', 'PRELOAD_TIMEOUT',
           'PRELOAD_LIMIT', 'ATTITUDE', 'ROLL', 'MODE', 'LOWER_FOLLOW', 'LIMIT_PRED']
GEARS = {0: 0.5, 1: 1.5, 2: 2.5, 3: 3.0, 4: 8.5}
SIDE_NAMES = {0: 'group', 1: 'left7', 2: 'right8', 3: 'both'}


def sname(v):
    return STAGES[v] if 0 <= v < len(STAGES) else f'UNKNOWN_{v}'


def rname(v):
    return REASONS[v] if 0 <= v < len(REASONS) else f'UNKNOWN_{v}'


def side_name(v):
    return SIDE_NAMES.get(v, f'unknown_{v}')


def gear_nm(v):
    return GEARS.get(v, 0.0)


def parse_live(path):
    rows, events, extras = [], [], []
    header = None
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.strip()
            if not line.startswith('LSC'):
                continue
            parts = line.split(',')
            tag = parts[0]
            if tag == 'LNS_HEADER':
                header = parts[1:]
            elif tag == 'LSC':
                if header is None:
                    raise ValueError('LSC 行早于 LNS_HEADER')
                if len(parts) - 1 != len(header):
                    raise ValueError(f'字段数不符: {len(parts)-1} != {len(header)}: {line[:80]}')
                row = {}
                for name, text in zip(header, parts[1:]):
                    if name in ('stage', 'reason', 'side', 'gear', 'paused', 'rawL', 'rawR', 'busok',
                                'stL', 'stR', 'reply_us', 'flags'):
                        try:
                            row[name] = int(text, 0)
                        except ValueError:
                            row[name] = text
                    elif name == 'us':
                        row[name] = int(text)
                    else:
                        row[name] = float(text)
                rows.append(row)
            elif tag == 'LNS_EVT':
                events.append({'raw': parts[1:]})
            elif tag in ('LNS_RESULT', 'LNS_BOOT', 'LNS_RUN'):
                extras.append((tag, parts[1:]))
    return rows, events, extras, header


def live_csv_row(row):
    qL, qR = row.get('qL', row.get('xL', 0.0)), row.get('qR', row.get('xR', 0.0))
    return {
        'us': row.get('us', 0),
        't_s': row.get('us', 0) / 1e6,
        'stage': row.get('stage', 0),
        'stage_name': sname(row.get('stage', 0)),
        'reason': row.get('reason', 0),
        'reason_name': rname(row.get('reason', 0)),
        'side': row.get('side', 0),
        'side_name': side_name(row.get('side', 0)),
        'gear': row.get('gear', 0),
        'gear_nm': gear_nm(row.get('gear', 0)),
        'paused': row.get('paused', 0),
        'rawL': row.get('rawL', 0), 'rawR': row.get('rawR', 0),
        'pL': row.get('pL', 0.0), 'pR': row.get('pR', 0.0),
        'qL': qL, 'qR': qR, 'q_diff': qL - qR,
        'refL': row.get('refL', 0.0), 'refR': row.get('refR', 0.0),
        'vL': row.get('vL', 0.0), 'vR': row.get('vR', 0.0),
        'uL': row.get('uL', 0.0), 'uR': row.get('uR', 0.0),
        'fbL': row.get('fbL', 0.0), 'fbR': row.get('fbR', 0.0),
        'ffL': row.get('ffL', 0.0), 'ffR': row.get('ffR', 0.0),
        'tLm': row.get('tLm', 0), 'tLr': row.get('tLr', 0),
        'tRm': row.get('tRm', 0), 'tRr': row.get('tRr', 0),
        'vbus': row.get('vbus', 0.0), 'busok': row.get('busok', 0),
        'stL': row.get('stL', 0), 'stR': row.get('stR', 0),
        'reply_us': row.get('reply_us', 0), 'flags': row.get('flags', 0),
    }


def write_live_csv(path, rows):
    if not rows:
        return
    out = [live_csv_row(r) for r in rows]
    cols = list(out[0].keys())
    with open(path, 'w', newline='', encoding='utf-8') as f:
        f.write(','.join(cols) + '\n')
        for r in out:
            f.write(','.join(str(r[c]) for c in cols) + '\n')


# ---- LnsRecord 二进制布局（小端，ARM32，_Static_assert 校验于 C 侧） ----
REC_MAGIC = 0x4c4e5331
REC_HEADER_FMT = '<5I'
REC_HEADER_SIZE = 20
REC_FIELDS_FMT = '<9I'
REC_FIELDS_SIZE = 36
REC_FINAL_FMT = '<4I'
REC_FINAL_SIZE = 16
SAMPLE_FMT = '<IHH18hBBBB'
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)
EVENT_FMT = '<6I12fHH4B2B5BxiI14f4B2f'
EVENT_SIZE = struct.calcsize(EVENT_FMT)
SAMPLE_OFFSET = 116
EVENT_OFFSET = 98420
RECORD_SIZE = 108916
LOG_SAMPLES = 2048
LOG_EVENTS = 64
assert SAMPLE_SIZE == 48, SAMPLE_SIZE
assert EVENT_SIZE == 164, EVENT_SIZE


def parse_binary(path):
    data = Path(path).read_bytes()
    if len(data) < RECORD_SIZE:
        raise ValueError(f'二进制太小: {len(data)} < {RECORD_SIZE}')
    data = data[:RECORD_SIZE]
    magic, version, size, site_mask, reset_csr = struct.unpack_from(REC_HEADER_FMT, data, 0)
    if magic != REC_MAGIC:
        raise ValueError(f'魔数不符: 0x{magic:08x} (期望 0x{REC_MAGIC:08x})')
    if size != RECORD_SIZE:
        raise ValueError(f'size 字段不符: {size}')
    begin_us, last_us, ticks, total, head, ev_total, ev_head, max_reply = \
        struct.unpack_from('<8I', data, 20)
    max_wire = struct.unpack_from('<2i', data, 52)
    max_fb = struct.unpack_from('<2i', data, 60)
    rxq_peak, worst_tick_us = struct.unpack_from('<2I', data, 68)
    max_rebound_e4 = struct.unpack_from('<2i', data, 76)
    max_power_cw, max_current_ca, max_roll_cd, max_pitch_cd = struct.unpack_from('<4i', data, 84)
    final_stage, final_reason, final_pass, final_side = struct.unpack_from('<4I', data, 100)
    count = min(total, LOG_SAMPLES)
    first = (head - count) % LOG_SAMPLES if total else 0
    rows = []
    for k in range(count):
        idx = (first + k) % LOG_SAMPLES
        off = SAMPLE_OFFSET + idx * SAMPLE_SIZE
        vals = struct.unpack_from(SAMPLE_FMT, data, off)
        (us, rawL, rawR, qL, qR, refL, refR, vL, vR,
         goalL, goalR, cmdL, cmdR, sentL, sentR, fbL, fbR,
         power_cw, vbus_cv, current_ca, roll_cd, stage, fault, info, status) = vals
        rows.append({
            'us': us, 't_s': us / 1e6,
            'stage': stage, 'stage_name': sname(stage),
            'reason': fault, 'reason_name': rname(fault),
            'side': 0, 'side_name': '',
            'gear': info & 3, 'gear_nm': gear_nm(info & 3),
            'paused': (info >> 2) & 1,
            'rawL': rawL, 'rawR': rawR,
            'qL': qL * 1e-4, 'qR': qR * 1e-4, 'q_diff': (qL - qR) * 1e-4,
            'refL': refL * 1e-4, 'refR': refR * 1e-4,
            'vL': vL * 1e-3, 'vR': vR * 1e-3,
            'goalL': goalL * 0.01, 'goalR': goalR * 0.01,
            'power_w': power_cw * 0.01 if (status & 0x40) else '',
            'vbus': vbus_cv * 0.01 if (status & 0x40) else '',
            'current_a': current_ca * 0.01 if (status & 0x40) else '',
            'roll_deg': roll_cd * 0.01 if (status & 0x80) else '',
            'power_valid': (status >> 6) & 1, 'attitude_valid': (status >> 7) & 1,
            'uL': cmdL * 0.01, 'uR': cmdR * 0.01,
            'sentL': sentL * 0.01, 'sentR': sentR * 0.01,
            'fbL': fbL * 0.01, 'fbR': fbR * 0.01,
            'ffL': '', 'ffR': '',
            'tLm': '', 'tLr': '', 'tRm': '', 'tRr': '',
            'stL': status & 3, 'stR': (status >> 2) & 3,
            'reply_us': '', 'flags': info,
        })
    ev_count = min(ev_total, LOG_EVENTS)
    ev_first = (ev_head - ev_count) % LOG_EVENTS if ev_total else 0
    events = []
    for k in range(ev_count):
        idx = (ev_first + k) % LOG_EVENTS
        off = EVENT_OFFSET + idx * EVENT_SIZE
        e = struct.unpack_from(EVENT_FMT, data, off)
        (us, stage, reason, flags, batch, ack,
         qL, qR, refL, refR, vL, vR, uL, uR, fbL, fbR, ffL, ffR,
         rawL, rawR, t0, t1, t2, t3, st0, st1, gear, step, side,
         first_fault, paused, supply_mv, radio,
         predL, predR, wmaxL, wmaxR, wminL, wminR, pdL, pdR, syncL, syncR,
         diff_rad, target_rad, absL, absR, pwr_valid, att_valid, pwr_bypass,
         limit_pred, limL, limR) = e
        events.append({
            'us': us, 't_s': us / 1e6,
            'stage': sname(stage), 'reason': rname(reason),
            'side': side, 'side_name': side_name(side),
            'gear': gear, 'gear_nm': gear_nm(gear), 'step': step, 'paused': paused,
            'flags': f'0x{flags:x}', 'batch': batch, 'ack': ack,
            'qL': qL, 'qR': qR, 'refL': refL, 'refR': refR,
            'vL': vL, 'vR': vR, 'uL': uL, 'uR': uR,
            'fbL': fbL, 'fbR': fbR, 'ffL': ffL, 'ffR': ffR,
            'rawL': rawL, 'rawR': rawR,
            'tLm': t0, 'tLr': t1, 'tRm': t2, 'tRr': t3,
            'stL': st0, 'stR': st1, 'vbus': supply_mv / 1000.0 if supply_mv >= 0 else '',
            'radio': f'0x{radio:x}', 'speed_tier': (radio >> 14) & 7,
            'pred_stopL': predL, 'pred_stopR': predR,
            'wmaxL': wmaxL, 'wmaxR': wmaxR, 'wminL': wminL, 'wminR': wminR,
            'pdL': pdL, 'pdR': pdR, 'syncL': syncL, 'syncR': syncR,
            'diff_rad': diff_rad, 'target_rad': target_rad,
            'abs_limitL': absL, 'abs_limitR': absR,
            'power_valid': pwr_valid, 'attitude_valid': att_valid,
            'power_bypass': pwr_bypass, 'limit_pred': limit_pred,
            'lim_sideL': limL, 'lim_sideR': limR,
        })
    meta = {
        'version': version, 'site_mask': site_mask, 'reset_csr': reset_csr,
        'begin_us': begin_us, 'last_us': last_us, 'ticks': ticks,
        'sample_total': total, 'event_total': ev_total,
        'max_reply_us': max_reply,
        'max_wire_cmN': max_wire, 'max_fb_cmN': max_fb,
        'rxq_peak': rxq_peak, 'worst_tick_us': worst_tick_us,
        'max_rebound_e4': max_rebound_e4,
        'max_power_cW': max_power_cw, 'max_current_cA': max_current_ca,
        'max_roll_cdeg': max_roll_cd, 'max_pitch_cdeg': max_pitch_cd,
        'final_stage': final_stage, 'final_reason': final_reason,
        'final_pass': final_pass, 'final_side': final_side,
    }
    # sample info 仅 2 位档位：用最近事件中的完整 gear 修正 sample 档位
    for row in rows:
        g = None
        for ev in events:
            if ev['us'] <= row['us']:
                g = ev.get('gear')
            else:
                break
        if g is not None:
            row['gear'] = g
            row['gear_nm'] = gear_nm(g)
    return rows, events, meta


def write_csv(path, rows):
    if not rows:
        return
    cols = list(rows[0].keys())
    with open(path, 'w', newline='', encoding='utf-8') as f:
        f.write(','.join(cols) + '\n')
        for r in rows:
            f.write(','.join(str(r[c]) for c in cols) + '\n')


def summarize_rows(rows, label):
    if not rows:
        print(f'{label}: 无样本行')
        return
    t0 = rows[0]['us']
    t1 = rows[-1]['us']
    def fnum(key, row):
        v = row.get(key, '')
        return float(v) if v not in ('', None) else None
    qs = [(fnum('qL', r), fnum('qR', r)) for r in rows]
    qs = [(a, b) for a, b in qs if a is not None and b is not None]
    us = [abs(fnum('sentL', r) if fnum('sentL', r) is not None else (fnum('uL', r) or 0.0)) for r in rows] + \
         [abs(fnum('sentR', r) if fnum('sentR', r) is not None else (fnum('uR', r) or 0.0)) for r in rows]
    fbs = [abs(fnum('fbL', r) or 0.0) for r in rows] + [abs(fnum('fbR', r) or 0.0) for r in rows]
    max_wire = max(us) if us else 0.0
    max_fb = max(fbs) if fbs else 0.0
    max_q = max((max(a, b) for a, b in qs), default=0.0)
    min_q = min((min(a, b) for a, b in qs), default=0.0)
    max_diff = max((abs(a - b) for a, b in qs), default=0.0)
    last = rows[-1]
    print(f'{label}: 样本 {len(rows)} 行，时长 {(t1-t0)/1e6:.3f} s，'
          f'末阶段={last.get("stage_name")} 末原因={last.get("reason_name")}')
    print(f'  q 范围 [{min_q:.6f}, {max_q:.6f}] rad，最大左右差 {max_diff:.6f} rad '
          f'({max_diff*180/3.141592653589793:.3f}°)，'
          f'max|sent|={max_wire:.3f} N·m，max|fb|={max_fb:.3f} N·m')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('input', type=Path)
    ap.add_argument('--csv', type=Path, help='输出逐拍解码 CSV')
    ap.add_argument('--events-csv', type=Path, help='输出事件 CSV（二进制模式）')
    ap.add_argument('--mode', choices=['auto', 'live', 'binary'], default='auto')
    ap.add_argument('--quiet', action='store_true', help='只写 CSV，不打印摘要')
    args = ap.parse_args()

    raw = args.input.read_bytes()[:4]
    mode = args.mode
    if mode == 'auto':
        mode = 'binary' if len(raw) == 4 and struct.unpack('<I', raw)[0] == REC_MAGIC else 'live'

    if mode == 'live':
        rows, events, extras, header = parse_live(args.input)
        if args.csv:
            out = [live_csv_row(r) for r in rows]
            if out:
                cols = list(out[0].keys())
                with open(args.csv, 'w', newline='', encoding='utf-8') as f:
                    f.write(','.join(cols) + '\n')
                    for r in out:
                        f.write(','.join(str(r[c]) for c in cols) + '\n')
        if not args.quiet:
            summarize_rows([live_csv_row(r) for r in rows], 'live')
            for tag, parts in extras:
                print(f'{tag}: ' + ','.join(parts))
            print(f'事件行数: {len(events)}')
            for ev in events[:64]:
                print('  EVT ' + ','.join(ev['raw']))
            if len(events) > 64:
                print(f'  ... 其余 {len(events)-64} 条见原文件')
    else:
        rows, events, meta = parse_binary(args.input)
        if args.csv:
            write_csv(args.csv, rows)
        if args.events_csv:
            write_csv(args.events_csv, events)
        if not args.quiet:
            summarize_rows(rows, 'binary')
            print(f'  version={meta["version"]} site=0x{meta["site_mask"]:02x} '
                  f'reset=0x{meta["reset_csr"]:08x} ticks={meta["ticks"]} '
                  f'samples={meta["sample_total"]} events={meta["event_total"]}')
            print(f'  max_reply_us={meta["max_reply_us"]} '
                  f'max_wire(sent)_cmN={tuple(meta["max_wire_cmN"])} '
                  f'max_fb_cmN={tuple(meta["max_fb_cmN"])}')
            print(f'  rxq_peak={meta["rxq_peak"]} worst_tick_us={meta["worst_tick_us"]} '
                  f'max_rebound_e4={tuple(meta["max_rebound_e4"])}')
            print(f'  max_power={meta["max_power_cW"]/100:.2f}W '
                  f'max_current={meta["max_current_cA"]/100:.2f}A '
                  f'max_roll={meta["max_roll_cdeg"]/100:.2f}° '
                  f'max_pitch={meta["max_pitch_cdeg"]/100:.2f}°')
            print(f'  final: stage={sname(meta["final_stage"])} '
                  f'reason={rname(meta["final_reason"])} '
                  f'pass={meta["final_pass"]} side={side_name(meta["final_side"])}')
            print(f'事件 {len(events)} 条:')
            for e in events:
                print(f'  t={e["t_s"]:8.3f}s st={e["stage"]:14s} rsn={e["reason"]:16s} '
                      f'side={e["side_name"]:6s} gear={e["gear_nm"]:.1f}N·m '
                      f'q=({e["qL"]:.5f},{e["qR"]:.5f}) u=({e["uL"]:.3f},{e["uR"]:.3f}) '
                      f'fb=({e["fbL"]:.3f},{e["fbR"]:.3f}) '
                      f'temp=({e["tLm"]},{e["tLr"]},{e["tRm"]},{e["tRr"]}) '
                      f'vbus={e["vbus"]} batch={e["batch"]} ack={e["ack"]}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
