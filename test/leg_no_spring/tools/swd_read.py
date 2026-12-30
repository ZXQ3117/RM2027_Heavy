#!/usr/bin/env python3
"""用 CMSIS-DAP/OpenOCD 在目标运行状态下读取 LSC 专项 SRAM 日志与状态。

不暂停 CPU、不复位、不写内存（与上游 step200/read_log.py 的运行中读取思路一致）。
OpenOCD 的 dump_image 通过 AHB-AP 直接读 SRAM，约 2.4 s 读完 88,148 字节记录。

用法：
  python3 -B tools/swd_read.py --out /tmp/lns_record.bin --state --csv /tmp/lsc.csv
  python3 -B tools/swd_read.py --elf .pio/build/lns_leg_no_spring/firmware.elf --state
"""
import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEFAULT_ELF = ROOT / '.pio/build/lns_leg_no_spring/firmware.elf'
RECORD_SIZE = 108916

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
           'PRELOAD_LIMIT', 'ATTITUDE', 'ROLL', 'MODE', 'LOWER_FOLLOW']
SIDE_NAMES = {0: 'group', 1: 'left7', 2: 'right8', 3: 'both'}


def find_openocd():
    cands = [
        Path.home() / '.platformio/packages/tool-openocd/bin/openocd',
        Path('/usr/bin/openocd'),
        Path('/usr/local/bin/openocd'),
    ]
    for c in cands:
        if c.is_file():
            return c, c.parent.parent / 'openocd/scripts'
    from shutil import which
    w = which('openocd')
    if w:
        p = Path(w)
        return p, p.parent.parent / 'openocd/scripts'
    raise FileNotFoundError('未找到 openocd（PlatformIO tool-openocd 或系统包）')


def symbols(elf):
    out = subprocess.check_output(['arm-none-eabi-nm', '-S', str(elf)], text=True)
    want = {'lns_record': RECORD_SIZE, 'lns_ctrl': 1360, 'lns_fb': 196}
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[3] in want:
            addr, size, name = int(parts[0], 16), int(parts[1], 16), parts[3]
            if size != want[name]:
                raise RuntimeError(f'{name} 大小变化 {size} != {want[name]}，请同步更新脚本布局')
            found[name] = addr
    missing = set(want) - set(found)
    if missing:
        raise RuntimeError(f'ELF 缺少符号: {sorted(missing)}')
    return found


def openocd_run(openocd, scripts, commands, timeout=15):
    cmd = [str(openocd), '-s', str(scripts),
           '-f', 'interface/cmsis-dap.cfg', '-c', 'transport select swd',
           '-f', 'target/stm32h7x.cfg', '-c', 'init']
    for c in commands:
        cmd += ['-c', c]
    cmd += ['-c', 'shutdown']
    p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       text=True, timeout=timeout)
    if p.returncode != 0:
        raise RuntimeError('OpenOCD 失败:\n' + p.stdout[-1200:])
    return p.stdout


def dump_memory(openocd, scripts, addr, size, out):
    log = openocd_run(openocd, scripts,
                      [f'dump_image {out} 0x{addr:08x} 0x{size:x}'])
    if not out.is_file() or out.stat().st_size != size:
        raise RuntimeError('dump_image 未生成预期长度文件\n' + log[-800:])
    return log


def parse_state(data):
    # ARM32 布局（arm-none-eabi-gcc offsetof：LnsControl=912、LnsDiag=204）
    u8 = lambda off: data[off]
    u16 = lambda off: struct.unpack_from('<H', data, off)[0]
    u32 = lambda off: struct.unpack_from('<I', data, off)[0]
    f32 = lambda off: struct.unpack_from('<f', data, off)[0]
    def pair_f(off):
        return [round(f32(off), 6), round(f32(off + 4), 6)]
    return {
        'd.stage': u8(0), 'd.first_fault': u8(7), 'd.fault_side': u8(8),
        'd.gear': u8(3), 'd.flags': u16(10),
        'd.x': pair_f(12), 'd.xref': pair_f(20), 'd.v': pair_f(28),
        'd.u_cmd': pair_f(36), 'd.ff': pair_f(44), 'd.fb': pair_f(60),
        'd.raw_pos': [u16(92), u16(94)], 'd.target': round(f32(96), 6),
        'd.gear_limit': round(f32(100), 4),
        'd.tick_count': u32(116), 'd.reply_dur_us': u32(120),
        'd.u_goal': pair_f(164), 'd.u_sent': pair_f(172),
        'd.speed_tier': u8(180), 'd.power_w': round(f32(188), 3),
        'd.pitch_deg': round(f32(192) * 57.2957795, 3),
        'd.roll_deg': round(f32(196) * 57.2957795, 3),
        'stage': u8(204), 'paused': u8(300),
        'gear_latched': u8(302), 'tier_latched': u8(303),
        'travel_latched': u8(304), 'mode_latched': u8(305),
        'x': pair_f(208), 'xref': pair_f(216), 'v': pair_f(224),
        'u': pair_f(232), 'fb': pair_f(248), 'ff': pair_f(256),
        'x_peak': pair_f(264), 'x_min': pair_f(272),
        'raw_pos': [u16(288), u16(290)], 'p_start': pair_f(560),
        'stop_anchor_x': pair_f(460), 'stop_anchor_valid': u8(468),
        'stop_pose_bad': u8(489), 'stop_pose_reason': u8(490),
        'radio_armed': u8(677), 'last_enabled': u8(678), 'last_proceed': u8(679),
        'detail_valid': [u8(1152), u8(1153)],
        'detail': [[u32(1048 + (side * 13 + k) * 4) for k in range(13)] for side in range(2)],
        'core_valid': [u8(1220), u8(1221)],
        'core': [[u32(1156 + (side * 8 + k) * 4) for k in range(8)] for side in range(2)],
    }

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--elf', type=Path, default=DEFAULT_ELF)
    ap.add_argument('--out', type=Path, default=Path('/tmp/lns_record.bin'),
                    help='LnsRecord 二进制输出路径')
    ap.add_argument('--state', action='store_true', help='同时读取 lns_ctrl 摘要')
    ap.add_argument('--csv', type=Path)
    ap.add_argument('--events-csv', type=Path)
    args = ap.parse_args()
    if not args.elf.is_file():
        print(f'缺少 ELF: {args.elf}', file=sys.stderr)
        return 2
    openocd, scripts = find_openocd()
    sym = symbols(args.elf)
    dump_memory(openocd, scripts, sym['lns_record'], RECORD_SIZE, args.out)
    data = args.out.read_bytes()
    magic, version, size, site, reset = struct.unpack_from('<5I', data, 0)
    if magic != 0x4c4e5331 or size != RECORD_SIZE:
        print(f'记录头异常 magic=0x{magic:08x} size={size}', file=sys.stderr)
        return 3
    cmd = [sys.executable, '-B', str(HERE / 'decode.py'), str(args.out)]
    if args.csv:
        cmd += ['--csv', str(args.csv)]
    if args.events_csv:
        cmd += ['--events-csv', str(args.events_csv)]
    subprocess.run(cmd, check=True)

    if args.state:
        with tempfile.TemporaryDirectory() as td:
            ctrl = Path(td) / 'ctrl.bin'
            dump_memory(openocd, scripts, sym['lns_ctrl'], 1360, ctrl)
            st = parse_state(ctrl.read_bytes())
            fbd = Path(td) / 'fb.bin'
            dump_memory(openocd, scripts, sym['lns_fb'], 196, fbd)
            fb = fbd.read_bytes()
        reason = REASONS[st['d.first_fault']] if st['d.first_fault'] < len(REASONS) else '?'
        stage = STAGES[st['stage']] if st['stage'] < len(STAGES) else '?'
        print('SWD lns_ctrl 摘要:')
        print(f"  LnsControl.stage={st['stage']}({stage}) d.stage={st['d.stage']} "
              f"d.first_fault={st['d.first_fault']}({reason}) "
              f"fault_side=0x{st['d.fault_side']:x}({SIDE_NAMES.get(st['d.fault_side'],'?')}) "
              f"d.flags=0x{st['d.flags']:x} gear={st['gear_latched']} "
              f"mode={st['mode_latched']} travel={st['travel_latched']} tier={st['tier_latched']} "
              f"gear_limit={st['d.gear_limit']:.2f} target={st['d.target']:.5f}")
        print(f"  paused={st['paused']} radio_armed={st['radio_armed']} "
              f"last_enabled={st['last_enabled']} last_proceed={st['last_proceed']}")
        print(f"  tick_count={st['d.tick_count']} reply_dur_us={st['d.reply_dur_us']} "
              f"raw_pos={st['raw_pos']} x={st['x']} xref={st['xref']}")
        print(f"  v={st['v']} u={st['u']} fb={st['fb']} ff={st['ff']}")
        print(f"  x_peak={st['x_peak']} x_min={st['x_min']} p_start={st['p_start']}")
        print(f"  d.u_goal={st['d.u_goal']} d.u_sent={st['d.u_sent']} "
              f"power_w={st['d.power_w']} pitch_deg={st['d.pitch_deg']} roll_deg={st['d.roll_deg']}")
        print(f"  stop_anchor_valid={st['stop_anchor_valid']} stop_anchor_x={st['stop_anchor_x']} "
              f"pose_bad=0x{st['stop_pose_bad']:x} pose_reason={st['stop_pose_reason']}")
        core_rids = [8, 7, 10, 14, 21, 22, 23, 9]
        for side in range(2):
            vals = []
            for k, rid in enumerate(core_rids):
                v = st['core'][side][k]
                if st['core_valid'][side] & (1 << k):
                    fv = struct.unpack('<f', struct.pack('<I', v))[0]
                    vals.append(f"RID{rid}=0x{v:08x}({v},f={fv:.4g})")
                else:
                    vals.append(f"RID{rid}=?")
            print(f"  core{7+side}: " + ' '.join(vals))
        detail_rids = [1, 3, 13, 16, 17, 18, 19, 20, 24, 30, 60, 80, 81]
        for side in range(2):
            vals = []
            for k, rid in enumerate(detail_rids):
                v = st['detail'][side][k]
                if st['detail_valid'][side] & (1 << k):
                    fv = struct.unpack('<f', struct.pack('<I', v))[0]
                    vals.append(f"RID{rid}=0x{v:08x}({v},f={fv:.4g})")
                else:
                    vals.append(f"RID{rid}=?")
            print(f"  detail{7+side}: " + ' '.join(vals))
        for side in range(2):
            o = side * 28
            print(f"  leg{7+side}: valid={fb[o]} enabled={fb[o+1]} fault={fb[o+2]} "
                  f"status={fb[o+3]} mos={fb[o+4]}C rotor={fb[o+5]}C "
                  f"raw={struct.unpack_from('<H', fb, o+6)[0]} "
                  f"pos={struct.unpack_from('<f', fb, o+12)[0]:.4f} "
                  f"vel={struct.unpack_from('<f', fb, o+16)[0]:.4f} "
                  f"tq={struct.unpack_from('<f', fb, o+20)[0]:.3f}")
        for i in range(2):
            o = 56 + i * 28
            print(f"  track{5+i}: valid={fb[o]} status={fb[o+3]} mos={fb[o+4]}C raw={struct.unpack_from('<H', fb, o+6)[0]}")
        print("  wheel_trip=0x%x" % fb[194])
    return 0


if __name__ == '__main__':
    sys.exit(main())
