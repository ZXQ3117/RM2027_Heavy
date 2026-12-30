#!/usr/bin/env python3
"""重装 LSC 专项串口诊断采集脚本（只读，不向目标发送任何数据）。

用法：
  python3 -B tools/serial_monitor.py --list
  python3 -B tools/serial_monitor.py --port auto --out capture.log --timeout 60
  python3 -B tools/serial_monitor.py --port /dev/ttyUSB0 --out capture.log --duration 30

--port auto 优先选择 /dev/ttyUSB* 或非 CMSIS-DAP 的 USB 串口；若只有
Horco CMSIS-DAP 虚拟 COM 则尝试 /dev/ttyACM* 并给出提示。
"""
import argparse
import glob
import sys
import time
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except Exception as exc:  # pragma: no cover
    print(f'需要 pyserial: {exc}', file=sys.stderr)
    raise SystemExit(2)


def candidate_ports():
    ports = []
    for p in list_ports.comports():
        # 只列 USB 串口/调试器虚拟 COM，忽略主板 ttyS*；
        # ttyS* 是芯片组原生串口，打开常报 I/O error。
        if p.device.startswith('/dev/ttyS'):
            continue
        if not (p.device.startswith('/dev/ttyUSB') or p.device.startswith('/dev/ttyACM')
                or p.device.startswith('/dev/cu.') or p.device.startswith('/dev/rfcomm')):
            continue
        desc = f'{p.device} | {p.description} | {p.manufacturer or ""} {p.product or ""}'
        is_dap = 'CMSIS-DAP' in (p.description or '') or 'CMSIS-DAP' in (p.product or '')
        ports.append({'device': p.device, 'desc': desc.strip(), 'dap': is_dap})
    return ports


def choose_port(port):
    ports = candidate_ports()
    if port and port != 'auto':
        return port
    for p in ports:
        if p['device'].startswith('/dev/ttyUSB') and not p['dap']:
            return p['device']
    for p in ports:
        if not p['dap']:
            return p['device']
    for p in ports:
        if p['device'].startswith('/dev/ttyACM'):
            return p['device']
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--list', action='store_true', help='列出串口设备')
    ap.add_argument('--port', default='auto')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--out', type=Path, help='保存原始文本日志')
    ap.add_argument('--timeout', type=float, default=0.0,
                    help='等待首字节的最长秒数；0 表示立即读取')
    ap.add_argument('--duration', type=float, default=0.0,
                    help='采集总时长秒数；0 表示一直采集直到 Ctrl-C 或 LNS_RESULT')
    ap.add_argument('--stop-on-result', action='store_true',
                    help='收到 LNS_RESULT 后停止')
    ap.add_argument('--quiet', action='store_true', help='不逐行打印，仅保存/摘要')
    args = ap.parse_args()

    if args.list:
        for p in candidate_ports():
            flag = ' [DAP-COM]' if p['dap'] else ''
            print(p['desc'] + flag)
        return 0

    dev = choose_port(args.port)
    if not dev:
        print('没有找到可用串口设备', file=sys.stderr)
        return 2
    print(f'打开 {dev} @ {args.baud} 8N1 ...', flush=True)
    out = None
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        out = open(args.out, 'w', encoding='utf-8')

    try:
        s = serial.Serial(dev, args.baud, timeout=0.1)
    except Exception as exc:
        print(f'打开失败: {exc}', file=sys.stderr)
        return 2
    try:
        s.dtr = True
        s.rts = True
    except Exception:
        pass

    start = time.monotonic()
    got = 0
    result_seen = False
    buf = b''
    try:
        while True:
            now = time.monotonic()
            if args.timeout and got == 0 and now - start > args.timeout:
                print(f'等待 {args.timeout:.1f}s 未收到任何字节', file=sys.stderr)
                return 3
            if args.duration and now - start > args.duration:
                break
            chunk = s.read(4096)
            if not chunk:
                continue
            got += len(chunk)
            buf += chunk
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                line = raw.rstrip(b'\r').decode('ascii', 'replace')
                if out:
                    out.write(line + '\n')
                    out.flush()
                if not args.quiet:
                    print(line, flush=True)
                if line.startswith('LNS_RESULT'):
                    result_seen = True
                    if args.stop_on_result:
                        break
            if result_seen and args.stop_on_result:
                break
    except KeyboardInterrupt:
        pass
    finally:
        s.close()
        if out:
            out.close()
    print(f'采集结束: {got} 字节，已保存 {args.out if args.out else "（未保存）"}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
