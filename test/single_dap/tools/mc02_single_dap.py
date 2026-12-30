#!/usr/bin/env python3
"""MC02 单DAP升级工具：DAP 在板2（SWD+UART1），板2 UART 经 CAN3 转发板1引导。
用法：
  python3 tools/mc02_single_dap.py probe --port /dev/ttyACM0
  python3 tools/mc02_single_dap.py update --port /dev/ttyACM0 --image-a slotA.bin --image-b slotB.bin
  python3 tools/mc02_single_dap.py flash-board2 --dap-serial 305410062834 --image bridge_board2.bin
  python3 tools/mc02_single_dap.py validate --image slotA.bin --slot A
"""
import argparse, struct, subprocess, sys, time, zlib
from pathlib import Path

ROLE_BOARD1 = 0x31443242
HELLO, BEGIN, DATA, FINISH = 1, 2, 3, 4
OK, BAD_SIZE, ORDER, WRITE_ERROR, BAD_IMAGE, TIMEOUT, BAD_PACKET, BAD_STATE, CURRENT = range(9)
STATUS_MASK = 0xFF
MAGIC = b"\xe7\xb1"
APP_BASE = {0: 0x08020200, 1: 0x08080200}
SLOT_BASE = {0: 0x08020000, 1: 0x08080000}
MAX_APP = 0x5FE00


def crc32(data):
    return zlib.crc32(data) & 0xFFFFFFFF


def encode_pairs(raw):
    out = bytearray(MAGIC)
    for b in raw:
        out.extend((0x80 | (b >> 4), 0x90 | (b & 0x0F)))
    return bytes(out)


def frame(op, arg, value, data=b""):
    if len(data) > 256 or len(data) % 4:
        raise ValueError("bad data length")
    words = len(data) // 4
    body = struct.pack("<BBII", op, words, arg, value) + data
    raw = body + struct.pack("<I", crc32(body))
    return encode_pairs(raw)


def validate_image(data, slot):
    if slot not in APP_BASE:
        raise ValueError("slot must be 0(A) or 1(B)")
    if not (0x204 <= len(data) <= MAX_APP) or len(data) % 4:
        raise ValueError("invalid image length (must be 4-byte aligned, 0x204..0x5FE00)")
    sp, pc = struct.unpack_from("<II", data)
    if not (0x24000000 < sp <= 0x24050000) or sp % 8:
        raise ValueError(f"invalid initial SP 0x{sp:08x}")
    base = APP_BASE[slot]
    if not (pc & 1) or not (base <= pc < base + len(data)):
        raise ValueError(f"reset vector 0x{pc:08x} not in slot{slot} app range 0x{base:x}")
    return data


def response(buf):
    if len(buf) < 16:
        return None
    magic, reply, count, arg, status, crc = struct.unpack("<2sBBIII", buf[:16])
    if magic != MAGIC or count != 0 or crc != crc32(buf[:12]):
        return None
    return reply & 0x7F, arg, status


def request(port, op, arg, value, data=b"", timeout=3.0, retries=3, allowed_status=()):
    packet = frame(op, arg, value, data)
    last = "timeout"
    for attempt in range(retries):
        port.write(packet)
        deadline = time.monotonic() + timeout
        buf = bytearray()
        while time.monotonic() < deadline:
            chunk = port.read(64)
            if chunk:
                buf.extend(chunk)
            if len(buf) >= 16:
                # 扫描同步字节，忽略板2诊断文本
                idx = buf.find(MAGIC)
                if idx >= 0 and len(buf) - idx >= 16:
                    r = response(bytes(buf[idx:idx + 16]))
                    if r and r[0] == op and r[1] == arg:
                        status = r[2]
                        if (status & STATUS_MASK) == OK or (status & STATUS_MASK) in allowed_status:
                            return status
                        if (status & STATUS_MASK) not in (TIMEOUT, BAD_PACKET):
                            raise RuntimeError(f"IAP status={status & STATUS_MASK} op={op} arg={arg:#x}")
                        last = f"IAP status={status & STATUS_MASK}"
                        break
                    del buf[:idx + 1]
                if len(buf) > 512:
                    del buf[:256]
            else:
                time.sleep(0.002)
        else:
            last = "timeout"
        if attempt + 1 < retries:
            time.sleep(0.1)
    raise TimeoutError(f"no valid response op={op} arg={arg:#x} ({last})")


def enter_bootloader(port):
    """通过板2桥接向板1应用发送AUTO_ENTER；应用复位进入板1常驻引导（不等应答）。"""
    port.write(frame(HELLO, 0x41555434, 0))
    time.sleep(0.50)
    port.reset_input_buffer()


def hello(port, timeout=0.6, total=8.0):
    end = time.monotonic() + total
    while time.monotonic() < end:
        try:
            st = request(port, HELLO, ROLE_BOARD1, 0, timeout=timeout, retries=1)
            return st
        except (TimeoutError, OSError):
            time.sleep(0.15)
    raise TimeoutError("board1 bootloader did not respond via bridge (reset both boards and retry)")


def upload(port, image, slot):
    size = len(image)
    crc = crc32(image)
    st = request(port, BEGIN, size, crc, timeout=15.0, retries=3, allowed_status=(CURRENT,))
    if (st & STATUS_MASK) == CURRENT:
        return False
    if ((st >> 8) & 1) != slot:
        raise RuntimeError("bootloader target slot changed")
    for off in range(0, size, 256):
        chunk = image[off:off + 256]
        if len(chunk) % 4:
            chunk += b"\xff" * (4 - len(chunk) % 4)
        request(port, DATA, off, 0, chunk, timeout=12.0, retries=3)
    request(port, FINISH, size, crc, timeout=20.0, retries=3)
    return True


def flash_board2(dap_serial, image):
    openocd = "openocd"
    target = Path(image).resolve()
    # 板2旧固件可能关闭SWD调试；connect_assert_srst在连接时保持复位穿swd。
    # .bin需显式0x08000000；.elf使用其自身加载地址。
    program_args = f"program {target}" + (" 0x08000000" if target.suffix.lower() == ".bin" else "") + " verify reset exit"
    cmd = [openocd, "-f", "interface/cmsis-dap.cfg", "-c",
           f"adapter serial {dap_serial}; transport select swd; reset_config srst_only srst_open_drain connect_assert_srst",
           "-f", "target/stm32h7x.cfg", "-c", program_args]
    print(" ".join(cmd))
    subprocess.run(cmd, check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="action", required=True)
    p = sub.add_parser("probe"); p.add_argument("--port", required=True)
    p.add_argument("--no-enter", action="store_true", help="不先发AUTO_ENTER（板1已处于引导窗口时）")
    p = sub.add_parser("update"); p.add_argument("--port", required=True)
    p.add_argument("--image-a", type=Path, required=True); p.add_argument("--image-b", type=Path, required=True)
    p.add_argument("--no-enter", action="store_true", help="不先发AUTO_ENTER（板1已处于引导窗口时）")
    p = sub.add_parser("flash-board2"); p.add_argument("--dap-serial", required=True); p.add_argument("--image", type=Path, required=True)
    p = sub.add_parser("validate"); p.add_argument("--image", type=Path, required=True); p.add_argument("--slot", choices=["A", "B"], required=True)
    p = sub.add_parser("selftest")
    args = ap.parse_args()
    if args.action == "flash-board2":
        flash_board2(args.dap_serial, args.image); return
    if args.action == "validate":
        slot = 0 if args.slot == "A" else 1
        data = validate_image(args.image.read_bytes(), slot)
        print(f"ok slot{args.slot} {len(data)} bytes crc32={crc32(data):08x}")
        return
    if args.action == "selftest":
        img = bytearray(0x400)
        struct.pack_into("<II", img, 0, 0x24050000, APP_BASE[0] + 0x101)
        validate_image(bytes(img), 0)
        wire = frame(DATA, 0x40, 0, bytes(range(256)))
        assert wire[:2] == MAGIC and len(wire) == 2 + 2 * (14 + 256)
        print("ok single dap tool selftest"); return
    import serial
    with serial.Serial(args.port, 115200, timeout=0.02, write_timeout=1) as port:
        port.reset_input_buffer()
        st = None
        if not args.no_enter:
            for _ in range(3):
                enter_bootloader(port)
                try:
                    st = hello(port, timeout=0.4, total=2.5)
                    break
                except TimeoutError:
                    continue
            if st is None:
                raise TimeoutError("board1 bootloader did not respond after AUTO_ENTER (check CAN3/bridge/reset)")
        else:
            st = hello(port)
        target = (st >> 8) & 1
        print(f"board1 bootloader OK, target slot={'AB'[target]}")
        if args.action == "probe":
            return
        path = args.image_a if target == 0 else args.image_b
        data = validate_image(path.read_bytes(), target)
        data += b"\xff" * (-len(data) % 4)
        print(f"image {path} {len(data)} bytes crc32={crc32(data):08x}")
        changed = upload(port, data, target)
        print("board1 image installed & verified" if changed else "board1 image already current")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        sys.exit(f"ERROR: {exc}")
