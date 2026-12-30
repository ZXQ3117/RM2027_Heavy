#!/usr/bin/env python3
"""TASK-027 串口日志记录（与 GUI/SWD 遥控并行使用；DAP 虚拟串口 /dev/ttyACM0）
用法: python3 tools/climb_log.py --out /tmp/climb_hr.log --seconds 120
开始发送 'h' 开启50Hz HR；结束再次 'h' 关闭；Ctrl-C 可提前结束。--send-z 先发 z 复位。
"""
import argparse, time, sys

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="/tmp/climb_hr.log")
    ap.add_argument("--seconds", type=float, default=0.0, help="0=一直记录直到Ctrl-C")
    ap.add_argument("--send-h", action="store_true", default=True)
    ap.add_argument("--send-z", action="store_true")
    a = ap.parse_args()
    import serial
    s = serial.Serial(a.port, a.baud, timeout=0.05)
    time.sleep(0.2)
    if a.send_z:
        s.write(b"z"); time.sleep(0.2)
    if a.send_h:
        s.write(b"h"); time.sleep(0.1)
        print("[log] 已发送 h 开启 50Hz HR；Ctrl-C 结束")
    t0 = time.time(); n = 0
    try:
        with open(a.out, "wb") as f:
            while True:
                if a.seconds and time.time() - t0 >= a.seconds:
                    break
                d = s.read(512)
                if d:
                    f.write(d); f.flush(); n += len(d)
    except KeyboardInterrupt:
        pass
    finally:
        try: s.write(b"h")
        except Exception: pass
        s.close()
    print(f"[log] 写入 {n} 字节 -> {a.out}")
if __name__ == "__main__":
    main()
