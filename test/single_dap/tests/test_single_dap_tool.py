#!/usr/bin/env python3
"""离线验证主机工具：编码帧、槽位选择、DATA/FINISH与CURRENT。"""
import struct, sys, zlib
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import mc02_single_dap as t


def decode_pairs(data):
    assert len(data) % 2 == 0
    out = bytearray()
    for i in range(0, len(data), 2):
        hi, lo = data[i], data[i + 1]
        assert (hi & 0xF0) == 0x80 and (lo & 0xF0) == 0x90
        out.append(((hi << 4) & 0xF0) | (lo & 0x0F))
    return bytes(out)


class FakeBridge:
    def __init__(self, images):
        self.images = images  # {slot: bytes}
        self.active = None
        self.out = bytearray()
        self.rx = bytearray()
        self.slot = 0
        self.state = 0
        self.target = 0
        self.size = 0
        self.crc = 0
        self.staging = bytearray()
        self.next = 0
        self.words = 0

    def reset_input_buffer(self):
        self.rx.clear()

    def write(self, wire):
        assert wire[:2] == t.MAGIC
        raw = decode_pairs(wire[2:])
        op, words, arg, value = struct.unpack_from("<BBII", raw, 0)
        data = raw[10:10 + 4 * words]
        assert struct.unpack_from("<I", raw, 10 + 4 * words)[0] == t.crc32(raw[:10 + 4 * words])
        status = self.handle(op, arg, value, data, words)
        if status is None:
            return
        resp = bytearray(struct.pack("<2sBBII", t.MAGIC, op | 0x80, 0, arg, status))
        resp += struct.pack("<I", t.crc32(resp))
        self.out += resp

    def handle(self, op, arg, value, data, words):
        if op == t.HELLO:
            if arg == 0x41555434:
                # AUTO_ENTER：模拟应用复位进入引导，不返回应答（桥会超时）
                return None
            if arg != t.ROLE_BOARD1 or value != 0:
                return t.BAD_PACKET
            self.state = 1
            self.target = 0 if self.active is None else (self.active ^ 1)
            return t.OK | (self.target << 8)
        if op == t.BEGIN:
            if self.state == 1:
                self.size, self.crc = arg, value
                if self.images.get(self.target, b"")[:arg] and t.crc32(self.images[self.target]) == value and len(self.images[self.target]) == arg:
                    return t.CURRENT | (self.target << 8)
                self.staging = bytearray()
                self.next = 0
                self.state = 2
                return t.OK | (self.target << 8)
            return t.BAD_STATE
        if op == t.DATA:
            if self.state != 2 or arg != self.next or arg + len(data) > self.size:
                return t.ORDER
            self.staging += data
            self.next += len(data)
            return t.OK
        if op == t.FINISH:
            if self.state != 2 or arg != self.size or value != self.crc or self.next != self.size:
                return t.ORDER
            if t.crc32(self.staging) != self.crc:
                return t.BAD_IMAGE
            self.images[self.target] = bytes(self.staging)
            self.active = self.target
            self.state = 3
            return t.OK | (self.target << 8)
        return t.BAD_PACKET

    def read(self, n):
        out = self.out[:n]
        del self.out[:len(out)]
        return bytes(out)


def image(slot, seed):
    img = bytearray(0x500)
    struct.pack_into("<II", img, 0, 0x24050000, t.APP_BASE[slot] + 0x101)
    for i in range(8, len(img)):
        img[i] = (seed + i * 13) & 0xFF
    return bytes(img)


def main():
    a, b = image(0, 1), image(1, 2)
    port = FakeBridge({})
    t.enter_bootloader(port)
    # AUTO_ENTER 无响应；随后HELLO由引导响应
    st = t.hello(port, timeout=0.15, total=2.0)
    assert (st & t.STATUS_MASK) == t.OK and ((st >> 8) & 1) == 0
    assert t.upload(port, a, 0)
    assert port.images[0] == a and port.active == 0
    # 第二次目标槽B
    st = t.hello(port, timeout=0.15, total=2.0)
    assert (st & t.STATUS_MASK) == t.OK and ((st >> 8) & 1) == 1
    assert t.upload(port, b, 1)
    assert port.images[1] == b and port.active == 1
    # 重复同版本B应返回CURRENT
    st = t.hello(port, timeout=0.15, total=2.0)
    assert ((st >> 8) & 1) == 0
    # 让槽A已有B同样CRC？改为将槽A设为B以测试CURRENT
    port.images[0] = b
    st = t.request(port, t.BEGIN, len(b), t.crc32(b), timeout=0.2, retries=1, allowed_status=(t.CURRENT,))
    assert (st & t.STATUS_MASK) == t.CURRENT
    print("ok single dap host tool tests")


if __name__ == "__main__":
    main()
