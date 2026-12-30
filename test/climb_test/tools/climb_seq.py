#!/usr/bin/env python3
"""TASK-027 climb_test 串行现场测试脚本（SWD 邮箱控制 + 串口 50Hz HR 记录）。

安全：--reset-first 会串口发 z 复位使能输出（腿/轮失能），必须确认车辆已可靠承托/在平地。
默认结束前释放 ARM（不立即失能，板端进入支撑保持 SAFE_HOLD）。

示例：
  # 模式2 自动回水平后履带慢速前进，记录50Hz HR（先复位到OFF）
  python3 tools/climb_seq.py --dap 305410062834 --reset-first \
      --gear 2 --speed 0 --torque 3 --level-seconds 3 \
      --track-seconds 1 --track-key W --hr-log /tmp/mode2_hr.log

  # 模式2 自动回水平后手动伸腿 R 0.35s，再履带前进1s
  python3 tools/climb_seq.py --dap 305410062834 --reset-first \
      --gear 2 --speed 0 --torque 3 --level-seconds 3 \
      --leg-key R --leg-seconds 0.35 --track-seconds 1 --track-key W \
      --hr-log /tmp/mode2_leg_hr.log
"""
import argparse
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import climb_remote as cr  # noqa: E402

KEYMAP = {"W": cr.K_W, "S": cr.K_S, "A": cr.K_A, "D": cr.K_D,
          "Q": cr.K_Q, "E": cr.K_E, "R": cr.K_R, "F": cr.K_F}


def open_serial(port, baud):
    try:
        import serial
        s = serial.Serial(port, baud, timeout=0.05)
        return s
    except Exception as exc:
        print(f"[serial] 未打开 {port}: {exc}")
        return None


def hr_summary(path, gear_mode):
    rows = []
    try:
        text = open(path, "rb").read().decode("utf-8", "replace").replace("\r", "\n")
    except OSError:
        print(f"[hr] 无文件 {path}")
        return
    for line in text.split("\n"):
        if not line.startswith("HR,"):
            continue
        f = line.split(",")
        if len(f) < 44:
            continue
        rows.append(f)
    if not rows:
        print("[hr] 无 HR 行")
        return
    print(f"[hr] 共 {len(rows)} 行 HR ({path})")
    modes = {}
    for f in rows:
        key = (f[2], f[5], f[7])
        modes[key] = modes.get(key, 0) + 1
    print("[hr] 分段 (mode,state,wheel_mode)->样本:", modes)
    # 腿/轮极值
    try:
        xL = [float(f[18]) for f in rows]
        xR = [float(f[19]) for f in rows]
        refL = [float(f[16]) for f in rows]
        refR = [float(f[17]) for f in rows]
        tqL = [float(f[20]) for f in rows]
        tqR = [float(f[21]) for f in rows]
        wcmd = [float(f[26]) for f in rows]
        wrpm = [[float(f[36 + i]) for f in rows] for i in range(4)]
        print(f"[hr] leg xL {min(xL):+.4f}..{max(xL):+.4f}  xR {min(xR):+.4f}..{max(xR):+.4f}  "
              f"refL {min(refL):+.4f}..{max(refL):+.4f} refR {min(refR):+.4f}..{max(refR):+.4f}")
        print(f"[hr] leg tqL {min(tqL):.1f}..{max(tqL):.1f}  tqR {min(tqR):.1f}..{max(tqR):.1f}")
        print(f"[hr] wheel cmd {min(wcmd):.1f}..{max(wcmd):.1f}  actual rpm max "
              + "/".join(f"{max(v):.1f}" for v in wrpm))
    except (ValueError, IndexError):
        pass


def main():
    ap = argparse.ArgumentParser(description="climb_test 现场顺序测试脚本")
    ap.add_argument("--elf", default=str(cr.DEFAULT_ELF))
    ap.add_argument("--dap", required=True)
    ap.add_argument("--serial", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--reset-first", action="store_true", help="串口发 z 复位/失能（需可靠承托）")
    ap.add_argument("--gear", type=int, default=2, choices=[1, 2, 5])
    ap.add_argument("--speed", type=int, default=0, help="速度档 0..6 (0.2..3.0 rad/s)")
    ap.add_argument("--torque", type=int, default=3, help="限矩档 0..3 (0.5..2.0 Nm)")
    ap.add_argument("--level-seconds", type=float, default=3.0, help="解锁后自动回水平等待")
    ap.add_argument("--leg-key", default="none", choices=["none", "R", "F"])
    ap.add_argument("--leg-seconds", type=float, default=0.0)
    ap.add_argument("--track-key", default="none", choices=["none", "W", "S", "A", "D", "Q", "E"])
    ap.add_argument("--track-seconds", type=float, default=0.0)
    ap.add_argument("--hold-seconds", type=float, default=0.4)
    ap.add_argument("--hr-log", default="", help="串口原始日志路径（默认 /tmp/climb_seq_hr.log）")
    ap.add_argument("--no-disarm", action="store_true", help="结束时保持 ARM（不推荐；松开空格即暂停）")
    args = ap.parse_args()
    hr_path = Path(args.hr_log or "/tmp/climb_seq_hr.log")
    hr_path.parent.mkdir(parents=True, exist_ok=True)

    ser = open_serial(args.serial, args.baud)
    buf = []
    stop = False

    def reader():
        while not stop:
            try:
                d = ser.read(512)
                if d:
                    buf.append(d)
            except Exception:
                break

    th = None
    if ser:
        th = threading.Thread(target=reader, daemon=True)
        th.start()
        time.sleep(0.25)
        if args.reset_first:
            ser.write(b"z")
            print("[serial] 已发送 z 复位/失能")
            time.sleep(0.3)
            while ser.in_waiting:
                buf.append(ser.read(ser.in_waiting))
        ser.write(b"h")  # 开50Hz HR
        time.sleep(0.15)

    try:
        with cr.CmSwd(args.elf, args.dap) as link:
            ri = cr.RemoteInput(gear=args.gear, speed_idx=args.speed, torque_idx=args.torque)

            def send(ms, keys=0, arm=None, confirm=False):
                ri.keys = keys
                if arm is not None:
                    if arm and not ri.armed:
                        ri.armed = True
                    elif not arm:
                        ri.armed = False
                w, cfg = ri.encode(confirm)
                link.write_frame(w, cfg)
                time.sleep(ms / 1000.0)

            for _ in range(4):
                send(30, 0, False)
            print("[seq] 初始:", cr.status_text(link.read_status()))
            for _ in range(4):
                send(30, 0, True)
            print("[seq] 解锁:", cr.status_text(link.read_status()))
            n = max(1, int(args.level_seconds / 0.03))
            for i in range(n):
                send(30, 0, True)
                if i % max(1, n // 5) == 0 or i == n - 1:
                    print(f"[seq] 回水平 {i*0.03:.2f}s:", cr.status_text(link.read_status()))
            if args.leg_seconds > 0 and args.leg_key != "none":
                m = max(1, int(args.leg_seconds / 0.03))
                for _ in range(m):
                    send(30, cr.K_SPACE | KEYMAP[args.leg_key], True)
                print(f"[seq] 手动腿 {args.leg_key} {args.leg_seconds}s:", cr.status_text(link.read_status()))
                for _ in range(5):
                    send(30, cr.K_SPACE, True)
            if args.track_seconds > 0 and args.track_key != "none":
                m = max(1, int(args.track_seconds / 0.03))
                for i in range(m):
                    send(30, cr.K_SPACE | KEYMAP[args.track_key], True)
                    if i == m - 1:
                        print("[seq] 运动末:", cr.status_text(link.read_status()))
            for _ in range(max(1, int(args.hold_seconds / 0.03))):
                send(30, 0, True)
            print("[seq] 停止推进/暂停:", cr.status_text(link.read_status()))
            if not args.no_disarm:
                for _ in range(10):
                    send(30, 0, False)
                print("[seq] ARM释放(安全保持):", cr.status_text(link.read_status()))
    finally:
        time.sleep(0.25)
        stop = True
        if ser:
            try:
                ser.write(b"h")  # 关 HR（如已关无副作用）；保留串口
                ser.close()
            except Exception:
                pass
        if buf:
            raw = b"".join(buf)
            hr_path.write_bytes(raw)
            print(f"[seq] 串口日志 -> {hr_path}")
            hr_summary(hr_path, args.gear)


if __name__ == "__main__":
    main()
