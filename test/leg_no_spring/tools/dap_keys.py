#!/usr/bin/env python3
"""双后腿气弹簧专项 · DAP 键鼠邮箱控制工具（沿用上游 yz_keyboard 位布局）。

通过后台 OpenOCD 的 telnet 端口以运行中 SWD 内存写更新 lns_dap.input，
不暂停 CPU、不复位。协议：
  0x400 固定档位(profile=1)
  bit11 ARM（T 解锁/SA 上；松开或 X/Esc 关停）
  bit10 SPACE（SD 上/运行保持）
  其余方向键/鼠标位移本专项不用，出现即触发摇杆离中保护。
交互：T=解锁  ESC/X=关停  空格=切换运行保持  Q=退出
脚本：--status / --arm-seconds N（无键盘自动解锁并运行 N 秒后关停）
"""
import argparse
import os
import re
import select
import socket
import subprocess
import sys
import tempfile
import termios
import time
import tty
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEFAULT_ELF = ROOT / '.pio/build/lns_leg_no_spring/firmware.elf'
sys.path.insert(0, str(HERE))
from decode import STAGES, REASONS, SIDE_NAMES  # noqa: E402

DAP_MAGIC = 0x4c534344
DAP_BYTES = 16
PROFILE = 1
YK_W, YK_S, YK_A, YK_D = 1, 2, 4, 8
YK_SHIFT, YK_CTRL, YK_Q, YK_E, YK_R, YK_F = 16, 32, 64, 128, 256, 512
YK_SPACE, YK_ARM = 1024, 2048
FRAME_PERIOD = 1.0 / 30.0


def find_openocd():
    cands = [Path.home() / '.platformio/packages/tool-openocd/bin/openocd',
             Path('/usr/bin/openocd'), Path('/usr/local/bin/openocd')]
    for c in cands:
        if c.is_file():
            return c, c.parent.parent / 'openocd/scripts'
    from shutil import which
    w = which('openocd')
    if w:
        p = Path(w)
        return p, p.parent.parent / 'openocd/scripts'
    raise FileNotFoundError('未找到 openocd')


def dap_symbol(elf):
    if not Path(elf).is_file():
        raise FileNotFoundError(f'缺少 ELF: {elf}')
    out = subprocess.check_output(['arm-none-eabi-nm', '-S', str(elf)], text=True)
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[3] == 'lns_dap':
            if int(parts[1], 16) != DAP_BYTES:
                raise RuntimeError(f'lns_dap 大小不是 {DAP_BYTES} 字节')
            return int(parts[0], 16)
    raise RuntimeError('ELF 中未找到 lns_dap 符号')


def check_dap_serial(serial):
    if not serial or not re.fullmatch(r'[A-Za-z0-9_-]{4,80}', serial):
        raise ValueError('必须用 --dap 提供至少四位 DAP 序列号尾号/完整序列号'
                         '（如 2834 或 305410062834），不允许自动选第一个探针')
    # OpenOCD 的 adapter serial 需要完整序列号；这里按上游 probe_for 语义用 USB sysfs
    # 将尾号解析为唯一匹配的 CMSIS-DAP（VID faed / Horco）。
    exact = []
    matches = []
    for dev in Path('/sys/bus/usb/devices').glob('*'):
        try:
            vid = (dev / 'idVendor').read_text().strip().lower()
            if vid != 'faed':
                continue
            sn = (dev / 'serial').read_text().strip()
        except OSError:
            continue
        if sn == serial:
            exact.append(sn)
        elif sn.lower().endswith(serial.lower()):
            matches.append(sn)
    if len(exact) == 1:
        return exact[0]
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        raise ValueError(f'DAP 尾号 {serial} 匹配到多个探针: {matches}')
    raise ValueError(f'未找到匹配的 CMSIS-DAP 序列号 {serial}（至少四位；可用完整序列号）')


class SwdLink:
    def __init__(self, elf=DEFAULT_ELF, dap_serial=None):
        self.openocd, self.scripts = find_openocd()
        self.elf = Path(elf)
        self.dap_serial = check_dap_serial(dap_serial)
        self.addr = dap_symbol(elf)
        self.proc = None
        self.sock = None
        self.flash_verified = False

    def __enter__(self):
        try:
            link = self._open()
            self.verify_flash()
            self.flash_verified = True
            return link
        except Exception:
            self.close()
            raise

    def _open(self):
        s = socket.socket()
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
        s.close()
        cmd = [str(self.openocd), '-s', str(self.scripts),
               '-f', 'interface/cmsis-dap.cfg',
               '-c', f'adapter serial {self.dap_serial}',
               '-c', 'transport select swd',
               '-f', 'target/stm32h7x.cfg',
               '-c', 'gdb port disabled', '-c', 'tcl port disabled',
               '-c', f'telnet port {port}', '-c', 'init']
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True)
        deadline = time.time() + 5.0
        while time.time() < deadline:
            if self.proc.poll() is not None:
                out = self.proc.stdout.read()
                raise RuntimeError('OpenOCD 启动失败:\n' + out[-1000:])
            try:
                self.sock = socket.create_connection(('127.0.0.1', port), timeout=1)
                break
            except OSError:
                time.sleep(0.05)
        if self.sock is None:
            self.proc.terminate()
            raise RuntimeError('OpenOCD telnet 端口未就绪')
        self.sock.settimeout(2.0)
        self._read_prompt()
        magic = self.read32(self.addr)
        if magic != DAP_MAGIC:
            self.close()
            raise RuntimeError(f'lns_dap magic=0x{magic:08x}，不是本专项键鼠固件')
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def _read_prompt(self):
        data = b''
        while b'> ' not in data and b'\x1a' not in data:
            chunk = self.sock.recv(4096)
            if not chunk:
                break
            data += chunk
        return data.decode('utf-8', 'replace')

    def cmd(self, text):
        self.sock.sendall((text + '\n').encode())
        out = self._read_prompt()
        if 'Error' in out:
            raise RuntimeError(f'OpenOCD 命令失败 {text}: {out.strip()}')
        return out

    def _drain_input(self, wait=0.003):
        self.sock.settimeout(wait)
        try:
            while True:
                chunk = self.sock.recv(4096)
                if not chunk:
                    break
        except (socket.timeout, OSError):
            pass
        finally:
            self.sock.settimeout(2.0)

    def read32(self, addr):
        last = ''
        for _ in range(5):
            try:
                self._drain_input()
                out = self.cmd(f'mdw 0x{addr:08x} 1')
                last = out
                m = re.search(r'0x[0-9a-fA-F]+:\s*([0-9a-fA-F]+)', out)
                if m:
                    return int(m.group(1), 16)
            except Exception as exc:
                last = str(exc)
            time.sleep(0.02)
        raise RuntimeError('无法解析 mdw 输出: ' + last)

    def write32(self, addr, value):
        self.cmd(f'mww 0x{addr:08x} 0x{value:08x}')

    def verify_flash(self):
        """比对板载 Flash 与本地 ELF 映像，不匹配时拒绝写入邮箱（参考上游 verified_symbol）。
        注意：不能用 OpenOCD `verify_image`，它默认在 SRAM 0x20000000 运行 cortex_m CRC
        工作区，会覆盖本固件的 .data（曾导致 _impure_ptr 损坏/预检 HardFault）。
        这里用 `dump_image` 直接经 AHB 读取 Flash 字节再在主机端逐字节比较。"""
        with tempfile.TemporaryDirectory() as td:
            binpath = Path(td) / 'firmware.bin'
            dumppath = Path(td) / 'flash_dump.bin'
            subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', str(self.elf),
                            str(binpath)], check=True)
            image = binpath.read_bytes()
            old_timeout = self.sock.gettimeout()
            self.sock.settimeout(10.0)
            try:
                self.cmd(f'dump_image {dumppath} 0x08000000 {len(image)}')
            finally:
                self.sock.settimeout(old_timeout)
            if not dumppath.is_file() or dumppath.stat().st_size != len(image):
                raise RuntimeError('Flash 读取失败，拒绝写入邮箱')
            if dumppath.read_bytes() != image:
                raise RuntimeError('板载固件与本地 ELF 不匹配，拒绝写入邮箱')

    def status(self):
        return self.read32(self.addr + 8)

    def read_config(self):
        return self.read32(self.addr + 12)

    def write_config(self, cfg):
        self.write32(self.addr + 12, cfg)

    def send_word(self, word):
        self.write32(self.addr + 4, word)

    def close(self):
        if self.sock:
            try:
                self.sock.sendall(b'shutdown\n')
            except OSError:
                pass
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.proc:
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
            self.proc = None


def encode(seq, armed, run):
    word = ((seq & 0xff) << 24) | (PROFILE << 12)
    if armed:
        word |= YK_ARM
        if run:
            word |= YK_SPACE
    return word


def describe(status):
    stage = status & 0xff
    reason = (status >> 8) & 0xff
    side = (status >> 16) & 0xff
    paused = (status >> 24) & 1
    armed = (status >> 25) & 1
    valid = (status >> 26) & 1
    held = (status >> 27) & 1
    finalized = (status >> 28) & 1
    passed = (status >> 29) & 1
    sname = STAGES[stage] if stage < len(STAGES) else f'?{stage}'
    rname = REASONS[reason] if reason < len(REASONS) else f'?{reason}'
    return (f'stage={sname}({stage}) reason={rname}({reason}) '
            f'side={SIDE_NAMES.get(side, side)} paused={paused} '
            f'armed/valid/held={armed}/{valid}/{held} '
            f'final={finalized} pass={passed}')


class Session:
    def __init__(self, link, period=FRAME_PERIOD, gear=4, speed_tier=0,
                 travel=0, mode=0, dir_retract=0, smooth=0):
        self.link = link
        self.seq = 0
        self.armed = False
        self.run = False
        self.gear = gear            # 0=0.5 N·m 单轴空载, 1=8.5 N·m 承重双腿
        self.speed_tier = speed_tier  # 0/1/2/3/4=0.5/1.0/1.5/0.3/0.6 rad/s
        self.travel = travel        # 0..8=5/10/15/20/30/40/45/50/60°
        self.mode = mode            # 0=双腿,1=仅左7,2=仅右8
        self.dir_retract = dir_retract  # 单轴空载方向 0=伸腿(下垂), 1=收腿(上抬)
        self.smooth = smooth        # 1=双腿收腿 TASK-008 平滑连续轨迹模式
        self.applied_config = None
        self.period = period
        self.sent = 0
        self.last_word = None
        self.apply_config()

    def config_word(self):
        # TASK-020 config v2：bit24..31 版本 0xA5；bit3..5 速度档；其余字段顺延
        return (self.gear & 7) | ((self.speed_tier & 7) << 3) | \
               ((self.travel & 15) << 6) | ((self.mode & 3) << 10) | \
               ((self.dir_retract & 1) << 12) | ((self.smooth & 1) << 13) | \
               (0xA5 << 24)

    def apply_config(self):
        cfg = self.config_word()
        if cfg != self.applied_config:
            self.link.write_config(cfg)
            self.applied_config = cfg

    def _check_disarmed(self):
        if self.armed:
            raise RuntimeError('已解锁/带电状态禁止换档/换行程/换模式；先按 X/关停放回 SAFE')

    def set_gear(self, gear):
        self._check_disarmed()
        if gear not in (0, 1, 2, 3, 4):
            raise ValueError('档位 0/1/2/3=0.5/1.5/2.5/3.0 N·m 单轴空载, 4=8.5 N·m 双腿承重')
        self.gear = gear
        self.apply_config()

    def set_speed_tier(self, tier):
        self._check_disarmed()
        if tier not in (0, 1, 2, 3, 4):
            raise ValueError('速度档只允许 0/1/2/3/4 = 0.5/1.0/1.5/0.3/0.6 rad/s')
        self.speed_tier = tier
        self.apply_config()

    def set_travel(self, travel):
        self._check_disarmed()
        if travel not in range(9):
            raise ValueError('行程档只允许 0..4')
        self.travel = travel
        self.apply_config()

    def set_mode(self, mode):
        self._check_disarmed()
        if mode not in (0, 1, 2):
            raise ValueError('模式只允许 0=双腿 / 1=仅左7 / 2=仅右8')
        self.mode = mode
        self.apply_config()

    def set_dir_retract(self, d):
        self._check_disarmed()
        if d not in (0, 1):
            raise ValueError('单轴方向只允许 0=伸腿(下垂) / 1=收腿(上抬)')
        self.dir_retract = d
        self.apply_config()

    def frame(self, max_wait=None):
        """按当前状态发一帧。ARM 上升沿自动先发一帧不带 SPACE 的解锁帧。"""
        word = encode(self.seq, self.armed, self.run)
        if self.armed and self.last_word is not None:
            last = self.last_word
            was_armed = bool(last & YK_ARM)
            if not was_armed and (word & YK_SPACE):
                word = encode(self.seq, True, False)  # 上升沿先不带键
                self.pending_run = True
        self.link.send_word(word)
        self.last_word = word
        self.seq = (self.seq + 1) & 0xff
        self.sent += 1
        if getattr(self, 'pending_run', False):
            self.pending_run = False

    def disarm_frames(self, seconds=0.25):
        self.armed = False
        self.run = False
        n = max(2, int(seconds / self.period))
        for _ in range(n):
            self.frame()
            time.sleep(self.period)


def interactive(link, period):
    sess = Session(link, period)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print('DAP 键鼠控制已连接（lns_dap @ 0x%08x）' % link.addr)
    print('操作：T=解锁   ESC/X=关停   空格=切换运行/暂停   Q=退出')
    print('失能可选：1/2/3/4=0.5/1.5/2.5/8.5 N·m  速度/行程/模式用命令行或改：r=行程  m=模式')
    print('提示：首次使用先按 T；运行前再按空格。ESP/退出会自动发送关停帧。')
    last_print = 0.0
    last_stage = -1
    next_t = time.monotonic()
    try:
        tty.setraw(fd)
        while True:
            timeout = max(0.0, next_t - time.monotonic())
            r, _, _ = select.select([fd], [], [], timeout)
            if r:
                ch = os.read(fd, 1)
                if not ch:
                    break
                c = ch.decode('latin1')
                if c in ('q', 'Q', '\x03'):
                    break
                if c in '12345':
                    try:
                        sess.set_gear(int(c) - 1)
                        print(f'\n[配置] 力矩档 -> {[0.5,1.5,2.5,3.0,8.5][int(c)-1]:.1f} N·m')
                    except Exception as exc:
                        print(f'\n[拒绝] {exc}')
                elif c in '345':
                    try:
                        sess.set_speed_tier(int(c) - 3)
                        print(f'\n[配置] 速度档 -> {[0.5,1.0,1.5][int(c)-3]:.1f} rad/s')
                    except Exception as exc:
                        print(f'\n[拒绝] {exc}')
                elif c in ('r',):
                    try:
                        sess.set_travel((sess.travel + 1) % 5)
                        print(f'\n[配置] 行程档 -> {[5,10,15,20,30,40,45,50,60][sess.travel]}°')
                    except Exception as exc:
                        print(f'\n[拒绝] {exc}')
                elif c in ('m',):
                    try:
                        sess.set_mode((sess.mode + 1) % 3)
                        print(f'\n[配置] 模式 -> {["双腿","仅左7","仅右8"][sess.mode]}')
                    except Exception as exc:
                        print(f'\n[拒绝] {exc}')
                if c in ('x', 'X', '\x1b'):
                    sess.armed = False
                    sess.run = False
                    print('\n[关停] 发送 ARM=0 帧')
                elif c in ('t', 'T'):
                    if sess.armed:
                        print('\n[已解锁]')
                    else:
                        sess.armed = True
                        sess.run = False
                        print('\n[解锁] 发送 ARM=1（空格切换运行）')
                elif c == ' ':
                    if not sess.armed:
                        print('\n[需先按 T 解锁]')
                    elif sess.run:
                        sess.run = False
                        print('\n[运行保持=0] 暂停')
                    elif last_stage == 3:  # LNS_STAGE_WAIT_RUN
                        sess.run = True
                        print('\n[运行保持=1]')
                    else:
                        print('\n[尚未到 WAIT_RUN，等待预检/使能完成后再按空格]')
                elif c in ('g', 'G'):
                    pass
            now = time.monotonic()
            if now >= next_t:
                next_t += sess.period
                if next_t < now - sess.period:
                    next_t = now + sess.period
                sess.frame()
                if now - last_print >= 0.3:
                    last_print = now
                    try:
                        st = link.status()
                        last_stage = st & 0xff
                        print('\r' + describe(st) + '    ', end='', flush=True)
                    except Exception as exc:
                        print('\r状态读取失败: %s' % exc, end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            sess.disarm_frames(0.3)
        except Exception:
            pass
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print('\n已发送关停帧并退出。')


def run_script(link, arm_seconds, period, gear=4, speed_tier=0, travel=0, mode=0, dir_retract=0, smooth=0):
    sess = Session(link, period, gear, speed_tier, travel, mode, dir_retract, smooth)
    print('同步关停帧...')
    sess.disarm_frames(0.2)
    print('解锁...')
    sess.armed = True
    sess.run = False
    sess.frame()
    # 等待预检与逐台使能完成到 WAIT_RUN(stage=3) 后才按空格；预检期间按键会被拒绝
    wait_deadline = time.monotonic() + 2.0
    st = link.status()
    while (st & 0xff) != 3 and time.monotonic() < wait_deadline:
        time.sleep(period)
        sess.frame()
        st = link.status()
    print('解锁后状态:', describe(st), flush=True)
    if (st & 0xff) != 3:
        print('未进入 WAIT_RUN，发送关停帧并退出（不按空格）。')
        sess.disarm_frames(0.3)
        print(describe(link.status()))
        return
    # 固件每 4 ms 采样一次邮箱，必须避免同一周期内连写两帧导致序号跳变被拒；
    # 等一个正常帧周期后再切换 SPACE 保持。
    time.sleep(period)
    print(f'运行保持（SPACE）{arm_seconds:.1f} s ...')
    sess.run = True
    end = time.monotonic() + arm_seconds
    last_print = 0.0
    last_send = time.monotonic(); max_gap = 0.0
    while time.monotonic() < end:
        sess.frame()
        now = time.monotonic()
        gap = now - last_send
        if gap > max_gap: max_gap = gap
        last_send = now
        if now - last_print >= 1.0:
            last_print = now
            try:
                st = link.status()
                print(describe(st), flush=True)
                if (st >> 28) & 1:  # finalized (DONE/FAULT 停机确认完成)
                    print('本轮已结束(finalized)，提前停止保持并发送关停帧。', flush=True)
                    break
            except Exception as exc:
                print('状态读取失败:', exc, flush=True)
            last_send = time.monotonic()  # 状态读取耗时后立即继续发送，避免心跳迟到
        dt = period - (time.monotonic() - last_send)
        if dt > 0: time.sleep(dt)
    print(f'控制帧最大发送间隔 {max_gap*1000:.1f} ms')
    print('发送关停帧...')
    sess.disarm_frames(0.3)
    print(describe(link.status()))


def run_arm_only(link, seconds, period, gear=4, speed_tier=0, travel=0, mode=0, dir_retract=0, smooth=0):
    sess = Session(link, period, gear, speed_tier, travel, mode, dir_retract, smooth)
    print('同步关停帧...')
    sess.disarm_frames(0.2)
    print('解锁（T/ARM，不按空格）...')
    sess.armed = True
    sess.run = False
    end = time.monotonic() + seconds
    last_print = 0.0
    st = 0xff
    while time.monotonic() < end:
        sess.frame()
        now = time.monotonic()
        if now - last_print >= 0.25:
            last_print = now
            try:
                st = link.status()
                print(describe(st), flush=True)
            except Exception as exc:
                print('状态读取失败:', exc, flush=True)
        time.sleep(period)
    print('发送关停帧...')
    sess.disarm_frames(0.3)
    print(describe(link.status()))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--elf', type=Path, default=DEFAULT_ELF)
    ap.add_argument('--dap', required=True,
                    help='CMSIS-DAP 序列号尾号/完整序列号（至少四位，如 2834）')
    ap.add_argument('--gear', type=int, default=4, choices=(0, 1, 2, 3, 4),
                    help='失能/未解锁时选择力矩档 0/1/2/3=0.5/1.5/2.5/3.0 N·m 单轴空载, 4=8.5 N·m 双腿承重')
    ap.add_argument('--speed-tier', type=int, default=0, choices=(0, 1, 2, 3, 4),
                    help='速度档 0/1/2/3/4=0.5/1.0/1.5/0.3/0.6 rad/s (TASK-020)')
    ap.add_argument('--travel', type=int, default=0, choices=tuple(range(9)),
                    help='失能/未解锁时选择行程档 0..4=5/15/30/45/60°')
    ap.add_argument('--mode', type=int, default=0, choices=(0, 1, 2),
                    help='失能/未解锁时选择模式 0=双腿, 1=仅左7, 2=仅右8')
    ap.add_argument('--dir', type=int, default=0, choices=(0, 1),
                    help='单轴空载方向 0=伸腿(朝下垂), 1=收腿(上抬)；仅单轴空载档有效')
    ap.add_argument('--smooth', type=int, default=0, choices=(0, 1),
                    help='1=双腿收腿使用 TASK-008 五次多项式/拟合前馈平滑模式')
    ap.add_argument('--status', action='store_true', help='只读校验/状态后退出')
    ap.add_argument('--arm-seconds', type=float, default=None,
                    help='脚本模式：解锁并保持空格运行 N 秒后关停')
    ap.add_argument('--arm-only', type=float, default=None,
                    help='脚本模式：只解锁（不按空格）保持 N 秒后关停')
    ap.add_argument('--period', type=float, default=FRAME_PERIOD,
                    help='控制帧周期秒，默认约 30 Hz')
    args = ap.parse_args()
    if args.smooth and not (args.gear == 4 and args.mode == 0 and args.dir == 1):
        ap.error('--smooth 1 仅允许 gear4 双腿收腿模式（mode=0, dir=1）')
    with SwdLink(args.elf, args.dap) as link:
        if args.status:
            print('lns_dap @ 0x%08x (Flash 与 ELF 校验通过, DAP=%s)' %
                  (link.addr, link.dap_serial))
            cfg = link.read_config()
            print(f'config=0x{cfg:x} gear={cfg & 7} speed_tier={(cfg >> 3) & 7} '
                  f'travel={(cfg >> 6) & 15} mode={(cfg >> 10) & 3} dir={(cfg >> 12) & 1} smooth={(cfg >> 13) & 1} ver=0x{(cfg >> 24) & 0xff:02x}')
            print(describe(link.status()))
            return 0
        if args.arm_only is not None:
            run_arm_only(link, args.arm_only, args.period, args.gear, args.speed_tier, args.travel, args.mode, args.dir, args.smooth)
            return 0
        if args.arm_seconds is not None:
            run_script(link, args.arm_seconds, args.period, args.gear, args.speed_tier, args.travel, args.mode, args.dir, args.smooth)
            return 0
        interactive(link, args.period)
    return 0


if __name__ == '__main__':
    sys.exit(main())
