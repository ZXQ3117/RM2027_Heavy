#!/usr/bin/env python3
"""TASK-027/033 MC02 履带+后腿/麦轮行走 电脑键鼠遥控 GUI（SWD 邮箱）。

运行：python3 tools/climb_remote.py --dap 305410062834 --elf .pio/build/climb_test/firmware.elf
TASK-033 行走构建：--elf .pio/build/walk_can2/firmware.elf（或 scripts/walk_remote.sh）
可选：--status 仅读状态；--selftest 只测试输入状态机不连接硬件；--port 虚拟串口仅诊断可选。
按键：关停后数字 1/2/4/5 选档(平地麦轮/履带+腿手动/伸腿后行走/爬坡)；
      T 中立解锁；按住空格 + W/S 前进后退；空格+A/D 横移(平地)/受限；空格+Q/E 转向；
      空格+R/F 后腿伸/收；Ctrl/Shift 慢/快比例；空格+轻按 G 单次确认；X 或 Esc 退出/急停请求；
      松开空格安全暂停（保持腿部/轮组）。
窗口失焦/关闭：清除按键与 ARM；板端100ms无新帧进入支撑保持（不立即失能）。
SWD 邮箱 g_cm_mailbox: magic,input,config,status,seq（CM_DAP_MAGIC=0x434c4d32）。
config: bit0..2 速度档(0..6) bit3..5 力矩档(0..3:0.5/1/1.5/2Nm) bit24..31=0xB7。
input: bit0..10 W/S/A/D/Shift/Ctrl/Q/E/R/F/Space; bit11 ARM; bit12..14 档位(1/2/4/5);
       bit15 CONFIRM; bit16..23 鼠标dx; bit24..31 序号。
"""
import argparse
import os
import re
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEFAULT_ELF = ROOT / ".pio/build/climb_test/firmware.elf"
MAGIC = 0x434C4D32
CFG_VER = 0xB7
CFG_VER_STEP = 0xB8
K_W, K_S, K_A, K_D = 1, 2, 4, 8
K_SHIFT, K_CTRL, K_Q, K_E, K_R, K_F = 16, 32, 64, 128, 256, 512
K_SPACE, K_ARM, K_CONFIRM = 1024, 2048, 32768
MOTION_MASK = K_W | K_S | K_A | K_D | K_Q | K_E | K_R | K_F
SPEEDS = [0.20, 0.45, 0.75, 1.0, 1.5, 2.0, 3.0]
TORQUES = [0.5, 1.0, 1.5, 2.0]
TORQUES_STEP = [0.5, 1.0, 1.5, 4.0]
GEARS = {1: "平地四轮", 2: "履带+后腿手动", 4: "伸腿保持后行走", 5: "爬坡联合"}
STAGE_KEY_CODES = {"a": 1, "b": 2, "d": 4, "e": 5, "f": 6}
STAGE_KEY_CONFLICT = 7

def torque_limits(step_build, mode_or_gear):
    """第10节：仅step构建模式5最高档4.0N·m；模式2/其他模式/原构建2.0N·m。"""
    if step_build and mode_or_gear in (5, "CLIMB"):
        return TORQUES_STEP
    return TORQUES


class RemoteInput:
    """与硬件无关的键鼠输入状态机（可主机测试焦点/解锁/去重/确认沿）。"""
    def __init__(self, gear=1, speed_idx=3, torque_idx=3, cfg_ver=CFG_VER):
        self.gear, self.speed_idx, self.torque_idx = gear, speed_idx, torque_idx
        self.cfg_ver = cfg_ver
        self.step_proto = (cfg_ver == CFG_VER_STEP)
        self.armed = False
        self.keys = 0
        self.dx = 0
        self.seq = 0
        self.confirm_prev = False
        self.stage_req_code = 0
        self.stage_req_seq = 0
        self.stage_req_hold = 0
        self.stage_pending = []

    def set_gear(self, g):
        if g in GEARS and not self.armed:
            self.gear = g
            self.stage_req_code = 0; self.stage_req_hold = 0; self.stage_pending.clear()
            return True
        return False

    def set_speed(self, idx):
        if 0 <= idx < len(SPEEDS) and not self.armed:
            self.speed_idx = idx
            return True
        return False

    def set_torque(self, idx):
        if 0 <= idx < len(TORQUES) and not self.armed:
            self.torque_idx = idx
            return True
        return False

    def config_word(self):
        w = (self.speed_idx & 7) | ((self.torque_idx & 3) << 3) | (self.cfg_ver << 24)
        if self.step_proto:
            w |= ((self.stage_req_code & 7) << 6) | ((self.stage_req_seq & 0x7F) << 9)
        return w

    def queue_stage(self, code):
        """第11节：阶段键按下沿独立入队，下一帧通过config保留位单次发往板端。"""
        if not self.step_proto:
            return
        self.stage_pending.append(int(code) & 7)
        if len(self.stage_pending) > 8:
            self.stage_pending = self.stage_pending[-8:]

    def want_arm(self):
        """T 解锁必须没有方向/腿键和鼠标增量（中立）。"""
        return self.armed

    def press_arm_toggle(self):
        if self.armed:
            self.armed = False
            self.keys = 0
            self.dx = 0
            self.confirm_prev = False
            self.stage_req_code = 0; self.stage_req_hold = 0; self.stage_pending.clear()
        else:
            if (self.keys & MOTION_MASK) == 0 and self.dx == 0:
                self.armed = True
                self.confirm_prev = False
                return True
        return False

    def focus_lost(self):
        """窗口失焦：清空按键/鼠标/ARM；不会自动恢复旧输入。"""
        self.keys = 0
        self.dx = 0
        self.armed = False
        self.confirm_prev = False
        self.stage_req_code = 0; self.stage_req_hold = 0; self.stage_pending.clear()

    def key_down(self, bit):
        self.keys |= bit

    def key_up(self, bit):
        self.keys &= ~bit

    def mouse_dx(self, dx):
        self.dx = max(-127, min(127, self.dx + int(dx)))

    def poll_clear_mouse(self):
        """鼠标 dx 每帧用后归零（与旧键盘工具一致）。"""
        dx = self.dx
        self.dx = 0
        return dx

    def encode(self, confirm_held=False):
        """生成新序号帧；G 仅按下沿置 confirm 位，持续按住不重复确认。"""
        self.seq = (self.seq + 1) & 0xFF
        dx = self.poll_clear_mouse()
        confirm = bool(confirm_held) and not self.confirm_prev
        self.confirm_prev = bool(confirm_held)
        w = self.keys & 0x7FF
        if self.armed:
            w |= K_ARM
        if confirm and self.armed:
            w |= K_CONFIRM
        w |= (self.gear & 7) << 12
        w |= (dx & 0xFF) << 16
        w |= self.seq << 24
        if self.step_proto:
            if self.stage_req_hold == 0 and self.stage_pending:
                code = self.stage_pending.pop(0)
                self.stage_req_seq = (self.stage_req_seq + 1) & 0x7F
                if self.stage_req_seq == 0:
                    self.stage_req_seq = 1
                self.stage_req_code = code
                self.stage_req_hold = 2
            cfg = self.config_word()
            if self.stage_req_hold > 0:
                self.stage_req_hold -= 1
                if self.stage_req_hold == 0:
                    self.stage_req_code = 0
            return w, cfg
        return w, self.config_word()


def find_openocd():
    cands = [Path.home() / ".platformio/packages/tool-openocd/bin/openocd",
             Path("/usr/bin/openocd"), Path("/usr/local/bin/openocd")]
    for p in cands:
        if p.is_file():
            return p, p.parent.parent / "openocd/scripts"
    raise FileNotFoundError("未找到 openocd")


def resolve_dap(serial):
    if not serial or not re.fullmatch(r"[A-Za-z0-9_-]{4,80}", serial):
        raise ValueError("必须用 --dap 提供至少四位 CMSIS-DAP 序列号尾号/完整序列号")
    exact, matches = [], []
    for dev in Path("/sys/bus/usb/devices").glob("*"):
        try:
            if (dev / "idVendor").read_text().strip().lower() != "faed":
                continue
            sn = (dev / "serial").read_text().strip()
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
        raise ValueError(f"DAP 尾号匹配多个探针: {matches}")
    raise ValueError(f"未找到匹配的 DAP 序列号 {serial}")


def box_symbol(elf, name, size=20):
    out = subprocess.check_output(["arm-none-eabi-nm", "-S", str(elf)], text=True)
    for line in out.splitlines():
        p = line.split()
        if len(p) >= 4 and p[3].startswith(name):
            if int(p[1], 16) < size:
                raise RuntimeError(f"{name} 大小不足 {size} 字节")
            return int(p[0], 16)
    raise RuntimeError(f"ELF 未找到符号 {name}")


def elf_has_symbol(elf, name):
    try:
        out = subprocess.check_output(["arm-none-eabi-nm", str(elf)], text=True)
    except Exception:
        return False
    for line in out.splitlines():
        p = line.split()
        if len(p) >= 3 and p[2].startswith(name):
            return True
    return False


class CmSwd:
    """后台 OpenOCD telnet 运行中内存读写（不 halt 内核/不复位）。"""
    def __init__(self, elf, dap):
        self.openocd, self.scripts = find_openocd()
        self.elf = Path(elf)
        self.dap = resolve_dap(dap)
        self.step_build = elf_has_symbol(self.elf, "g_cm_step_policy_build")
        self.addr = box_symbol(self.elf, "g_cm_mailbox", 24)
        self.cmd_seq = 0
        self.proc, self.sock = None, None

    def __enter__(self):
        s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
        cmd = [str(self.openocd), "-s", str(self.scripts), "-f", "interface/cmsis-dap.cfg",
               "-c", f"adapter serial {self.dap}", "-c", "transport select swd",
               "-f", "target/stm32h7x.cfg", "-c", "gdb port disabled", "-c", "tcl port disabled",
               "-c", f"telnet port {port}", "-c", "init"]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        deadline = time.time() + 5.0
        while time.time() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError("OpenOCD 启动失败:\n" + self.proc.stdout.read()[-800:])
            try:
                self.sock = socket.create_connection(("127.0.0.1", port), timeout=1)
                break
            except OSError:
                time.sleep(0.05)
        if self.sock is None:
            self.close(); raise RuntimeError("OpenOCD telnet 未就绪")
        self.sock.settimeout(2.0); self._read_prompt()
        magic = self.read32(self.addr)
        if magic not in (0, MAGIC):
            self.close(); raise RuntimeError(f"g_cm_mailbox magic=0x{magic:08x}, 固件不匹配")
        self.write32(self.addr, MAGIC)
        return self

    def __exit__(self, *a):
        self.close()

    def _read_prompt(self):
        data = b""
        while b"> " not in data and b"\x1a" not in data:
            c = self.sock.recv(4096)
            if not c: break
            data += c
        return data.decode("utf-8", "replace")

    def cmd(self, text):
        self.sock.sendall((text + "\n").encode())
        out = self._read_prompt()
        if "Error" in out:
            raise RuntimeError(f"OpenOCD 失败 {text}: {out.strip()}")
        return out

    def read32(self, addr):
        for _ in range(5):
            out = self.cmd(f"mdw 0x{addr:08x} 1")
            m = re.search(r"0x[0-9a-fA-F]+:\s*([0-9a-fA-F]+)", out)
            if m: return int(m.group(1), 16)
            time.sleep(0.01)
        raise RuntimeError("mdw 解析失败")

    def write32(self, addr, val):
        self.cmd(f"mww 0x{addr:08x} 0x{val & 0xFFFFFFFF:08x}")

    def write_frame(self, word, config):
        self.write32(self.addr + 8, config)
        self.write32(self.addr + 4, word)
        self.write32(self.addr, MAGIC)

    def read_status(self):
        return self.read32(self.addr + 12)

    def read_diag(self):
        # TASK-033 walk_can2：mailbox seq 字段复用为行走门禁/功率/腿状态诊断字
        return self.read32(self.addr + 16)

    def read_stage_info(self):
        # TASK-027第11节 step_can2_no_50w：追加字段(偏移24)，旧固件不读取
        return self.read32(self.addr + 24) if self.step_build else 0

    def read_power_info(self):
        # TASK-027第9节 step_can2_no_50w：建议缩放/实际输出/旁路/未知状态(偏移28)
        return self.read32(self.addr + 28) if self.step_build else 0

    def send_command(self, code):
        """运行中命令：1=复位/失能(z)，2=急停(e→安全保持)；bit16..31=0x434D"""
        self.cmd_seq = (self.cmd_seq + 1) & 0xFF
        if self.cmd_seq == 0:
            self.cmd_seq = 1
        val = 0x434D0000 | ((self.cmd_seq & 0xFF) << 8) | (code & 0xFF)
        self.write32(self.addr + 20, val)

    def close(self):
        # Horco CMSIS-DAP在OpenOCD graceful shutdown的SWD-to-JTAG切换后可能卡死
        # (下次CMD_INFO失败需物理插拔)；这里只关闭本地socket并直接结束OpenOCD进程。
        if self.sock:
            try: self.sock.close()
            except OSError: pass
            self.sock = None
        if self.proc:
            try:
                self.proc.kill()
                self.proc.wait(timeout=3)
            except Exception:
                pass
            self.proc = None


CLIMB_STAGES = ["A_PREP", "B_CONTACT", "C_PULL_LEG", "D_FRONT_ON", "E_TRANSFER", "F_PULL_REAR", "DONE"]
WALK_STAGES = ["W_PREP", "W_EXTEND", "W_HOLD", "W_STRAIGHT", "W_FULL", "W_LOWER", "W_RECOVER", "W_DONE"]
MODES = {0: "OFF", 1: "WHEEL", 2: "MANUAL", 3: "REMOTE", 4: "WALK", 5: "CLIMB"}
FAULTS = ["NONE", "FEEDBACK", "TEMP", "TORQUE", "SPEED", "STALL", "SYNC", "ESTOP", "STATUS", "CONFIG", "WHEEL", "INPUT"]
ENDS = ["NONE", "PAUSED", "STOPPED", "FAULT", "DONE"]
STAGE_RESULT_NAMES = ["NONE", "ACCEPTED", "IDEMPOTENT", "REJECTED", "CONFIRM_OK", "CONFIRM_REJ"]
STAGE_REJECT_NAMES = ["NONE", "NOT_ARMED", "NOT_MODE5", "CONFLICT", "C_UNAVAILABLE", "JUMP", "BACK",
                      "KEYS_HELD", "SAFE_HOLD", "INVALID", "WHEEL_STOP", "WHEEL_HOLD", "LEG_STILL",
                      "LEG_TRACK", "LEG_POSE", "TRK_STILL"]
CONFIRM_REJECT_NAMES = ["OK", "NOT_NEUTRAL", "TRK_STILL", "FB", "A_NOT_LEVEL", "LEG_STILL", "LEG_TRACK",
                        "E_NOT_RETRACTED", "PAUSED", "WHEEL_STILL", "WALK_GATE", "WRONG_STAGE"]

def decode_stage_info(w):
    res = w & 7
    rej = (w >> 3) & 0xF
    seq = (w >> 7) & 0xFF
    lat = (w >> 15) & 0xFF
    req = (w >> 23) & 0xF
    if res in (4, 5):
        rej_s = CONFIRM_REJECT_NAMES[rej] if rej < len(CONFIRM_REJECT_NAMES) else "?"
    else:
        rej_s = STAGE_REJECT_NAMES[rej] if rej < len(STAGE_REJECT_NAMES) else "?"
    return {"result": res, "result_name": STAGE_RESULT_NAMES[res] if res < len(STAGE_RESULT_NAMES) else "?",
            "reject": rej, "reject_name": rej_s, "seq": seq, "latency_ms": lat, "req": req}

def decode_power_info(w):
    return {
        "valid": bool(w & 1), "bypass": bool((w >> 1) & 1), "virtual": bool((w >> 2) & 1),
        "over_limit": bool((w >> 3) & 1), "over_work": bool((w >> 4) & 1),
        "measurement_present": bool((w >> 5) & 1), "measurement_conflict": bool((w >> 6) & 1),
        "model_valid": bool((w >> 7) & 1), "measured_valid": bool((w >> 8) & 1),
        "fresh": bool((w >> 9) & 1),
        "advised_scale": ((w >> 16) & 0xFF) / 100.0,
        "actual_scale": ((w >> 24) & 0xFF) / 100.0,
    }


def decode_status(s):
    mode = MODES.get(s & 7, "?")
    stages = WALK_STAGES if mode == "WALK" else CLIMB_STAGES
    stage_i = (s >> 3) & 7
    stage = stages[min(stage_i, len(stages) - 1)]
    return {
        "mode": mode, "stage": stage,
        "fault": FAULTS[min((s >> 6) & 15, len(FAULTS) - 1)],
        "end": ENDS[min((s >> 10) & 7, 4)],
        "safe": bool((s >> 13) & 1), "paused": bool((s >> 14) & 1),
        "armed": bool((s >> 15) & 1), "held": bool((s >> 16) & 1),
        "trk_en": bool((s >> 17) & 1), "leg_en": bool((s >> 18) & 1),
        "wheel_mode": (s >> 19) & 3, "wheel_fault": bool((s >> 21) & 1),
    }


def status_text(s):
    st = decode_status(s)
    safe = "SAFE_HOLD" if st["safe"] else ("PAUSED" if st["paused"] else "ACTIVE")
    return (f"mode={st['mode']} stage={st['stage']} fault={st['fault']} end={st['end']} {safe} "
            f"armed={int(st['armed'])} held={int(st['held'])} trk_en={int(st['trk_en'])} leg_en={int(st['leg_en'])} "
            f"wheel_mode={st['wheel_mode']} wheel_fault={int(st['wheel_fault'])}")


def run_gui(link):
    import time
    import tkinter as tk
    from tkinter import messagebox
    import tkinter.font as tkfont

    STEP_BUILD = getattr(link, "step_build", False)
    ri = RemoteInput(cfg_ver=CFG_VER_STEP if STEP_BUILD else CFG_VER)
    STEP_NOTICE = "模式5临时取消50 W限功率（功率计算/日志/未知状态保留，非50W合规）"
    root = tk.Tk()
    root.title("MC02 联合爬坡遥控 · 电脑键鼠")
    root.geometry("1060x800")
    root.minsize(980, 720)
    BG, CARD, CARD2 = "#0f141b", "#18212c", "#202c3a"
    FG, MUTED, BORDER = "#e8eef5", "#8b9bb0", "#2c3b4d"
    ACCENT, OK, WARN, ERR, BLUE = "#3ea6ff", "#2ecc71", "#f39c12", "#e74c3c", "#59c3ff"
    root.configure(bg=BG)
    fams = set(tkfont.families(root))
    family = next((f for f in ("Noto Sans CJK SC", "Microsoft YaHei", "WenQuanYi Micro Hei",
                               "PingFang SC", "Noto Sans", "DejaVu Sans") if f in fams), "TkDefaultFont")
    def F(size=11, weight="normal"):
        return (family, size, weight)

    MODE_CN = {"OFF": "关停 OFF", "WHEEL": "平地四轮 WHEEL", "MANUAL": "履带+后腿手动 MANUAL",
               "REMOTE": "遥控 REMOTE", "WALK": "伸腿保持后行走 WALK", "CLIMB": "爬坡联合 CLIMB"}
    STAGE_CN = {"A_PREP": "A 准备/对正", "B_CONTACT": "B 履带触坡", "C_PULL_LEG": "C 牵引+伸腿保姿",
                "D_FRONT_ON": "D 前轮上坡", "E_TRANSFER": "E 支撑转移/收腿", "F_PULL_REAR": "F 后轮登顶", "DONE": "完成 DONE",
                "W_PREP": "停稳准备", "W_EXTEND": "5°小行程伸腿", "W_HOLD": "伸腿保持/确认",
                "W_STRAIGHT": "低速直行(≤100rpm)", "W_FULL": "全向行走(≤100rpm)",
                "W_LOWER": "受控回落", "W_RECOVER": "落地/失能确认", "W_DONE": "退出完成"}
    STAGE_CN_STEP = dict(STAGE_CN)
    STAGE_CN_STEP.update({"A_PREP": "A 对正", "B_CONTACT": "B 接触与抬升", "C_PULL_LEG": "（C已取消）",
                          "D_FRONT_ON": "D 前移", "E_TRANSFER": "E 转移支撑", "F_PULL_REAR": "F 登顶",
                          "DONE": "完成 DONE"})
    STAGE_ORDER = ["A_PREP", "B_CONTACT", "C_PULL_LEG", "D_FRONT_ON", "E_TRANSFER", "F_PULL_REAR", "DONE"]
    STAGE_CHIPS = ["A 准备", "B 触坡", "C 牵伸", "D 前上", "E 转移", "F 登顶", "完成"]
    STAGE_CHIPS_STEP = ["A 对正", "B 接触抬升", "—", "D 前移", "E 转移", "F 登顶", "完成"]
    WALK_STAGE_ORDER = ["W_PREP", "W_EXTEND", "W_HOLD", "W_STRAIGHT", "W_FULL", "W_LOWER", "W_RECOVER", "W_DONE"]
    WALK_STAGE_CHIPS = ["停稳", "伸腿5°", "保持", "直行", "全向", "回落", "确认", "完成"]
    FAULT_CN = {"NONE": "无故障", "FEEDBACK": "反馈超时", "TEMP": "80°C 过温", "TORQUE": "力矩越限",
                "SPEED": "超速", "STALL": "堵转", "SYNC": "同步/姿态/横滚", "ESTOP": "急停",
                "STATUS": "驱动状态异常", "WHEEL": "轮组故障", "INPUT": "输入失联"}
    END_CN = {"NONE": "", "PAUSED": "安全暂停", "STOPPED": "停止", "FAULT": "故障保持", "DONE": "完成"}
    WHEEL_CN = {0: "OFF 自由/零输出", 1: "HOLD 四轮驻车", 2: "SPEED 速度环", 3: "ZERO 停稳回零"}
    GATE_CN = ["OK", "腿未失能", "腿姿态未确认", "履带状态非0", "四轮反馈缺失", "功率无效",
               "四轮未停稳", "IMU无效", "腿部跟踪/负载", "保持超时", "支撑确认"]
    LP_CN = ["IDLE", "PRECHECK", "ENABLE", "PRELOAD", "HOME", "EXTEND", "HOLD", "LOWER",
             "UNLOAD", "DISABLING", "DONE", "FAULT"]
    GEAR_COLOR = {1: "#1f6feb", 2: "#8e44ad", 4: "#b7791f", 5: "#2d7d46"}
    MODE_HELP = {
        1: ("【模式 1 · 平地四轮行走】  常态不使能后腿/履带（只读核对状态0与自然停车姿态）\n"
            "  空格 + W / S ：前进 / 后退          空格 + A / D ：左 / 右横移\n"
            "  空格 + Q / E ：左 / 右转向（四麦轮等比限幅）   鼠标可转向微调\n"
            "  停稳中立轻按 G ：选择/取消驻车 HOLD（普通停稳为 ZERO 零输出）\n"
            "  IMU有效且有平移请求时启用限幅航向保持（串口 1 切换）；松空格=受控减速\n"
            "  无有效功率模型/实测时禁止主动行走；运行中失效受控减速"),
        2: ("【模式 2 · 履带 + 后腿手动】\n"
            "  空格 + W / S ：履带前进 / 后退（履带只正反转，无转向差速）\n"
            "  空格 + R / F ：后腿伸展 / 回收（0.12 rad/s，松手保持当前位置；不自动回水平）\n"
            "  四麦轮不使能；空格+A/D/Q/E 无动作；G 无功能\n"
            "  松开空格=暂停保持；T失焦=SAFE_HOLD（履带停、腿保持、四轮HOLD）"),
        4: ("【模式 4 · 伸腿保持后行走（walk_can2）】\n"
            "  停稳准备：四轮HOLD，双腿失能；空格+中立轻按 G 启动 5° 小行程伸腿\n"
            "  伸腿保持：前轮HOLD/后轮自由；到位后保持不自动回落（60s时限仅禁止起步）\n"
            "  起步：停稳中立轻按 G 进入 ≤100 转子rpm 仅 W 直行；停稳后再 G 解锁全向\n"
            "  回落：停稳后用中立按住 F 0.5s（需 IMU/功率/双腿跟踪确认、无故障）\n"
            "  落地+双腿新鲜失能ACK+轮组停稳后才完成；T 锁定退出"),
        5: ("【模式 5 · 爬坡联合分阶段】\n"
            "  A 准备：空格+WASD/QE 四轮行驶对正；双腿自动回水平\n"
            "  B 触坡 / C 牵引：空格+W/S 履带前后；空格+R/F 调腿；四轮自由\n"
            "  D 前轮上 / F 后轮上：空格+WASD/QE 四轮驱动/转向；腿保持（F禁R/F）\n"
            "  E 支撑转移：四轮HOLD；空格+R/F 收/伸后腿\n"
            "  阶段确认：松开方向/腿键和鼠标，保持按住空格，轻按一次 G（需履带停稳）"),
    }
    STEP_HELP_5 = ("【模式5 · step_can2_no_50w 上台阶（A/B/D/E/F选阶段）】  ⚠ 模式5临时取消50 W限功率（仅记录，非50W合规；缺测显示未知）\n"
                   "  阶段：A 对正 → B 接触与抬升 → D 前移 → E 转移支撑 → F 登顶；C已取消，不用G跨阶段\n"
                   "  T解锁；阶段键 A/B/D/E/F 按下沿选阶段(可运动中)；空格为运动许可；G仅F阶段后一次结束确认→DONE\n"
                   "  空格+W/S：前进/后退   空格+左右箭头：横移   空格+Q/V：左/右转   鼠标转向沿用\n"
                   "  B：空格+W履带牵引(麦轮自由)；同时空格+R伸腿 / 空格+下箭头收腿，松腿键保持\n"
                   "  D：空格+W四轮低速前移，腿保持支撑；E：四轮HOLD建立且停稳后 空格+下箭头收腿，松键取消\n"
                   "  F：空格+W前两轮牵引；后轮悬空自由随动，实测滚动后平滑接入；双后轮登顶停稳后G结束\n"
                   "  急停：急停按钮 或 X/Esc(先发送急停再退出)；限矩最高档每侧4.0 N·m(低档0.5/1.0/1.5)")
    GENERAL_HELP = ("通用：T 中立解锁/锁定   [ / ] 速度档   - / = 限矩档   急停按钮(安全保持)   Z 复位/失能(需确认+外部承托)   C 陀螺仪零位(仅未解锁)   X / Esc 急停后退出\n"
                    "注：解锁后禁止切模式/调参数；松开空格=安全暂停；窗口失焦/关闭自动清输入并 SAFE_HOLD")

    def card(parent, **pack):
        f = tk.Frame(parent, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        if pack:
            f.pack(**pack)
        return f

    def label(parent, var=None, text="", size=11, weight="normal", fg=FG, bg=None, anchor="w", **kw):
        return tk.Label(parent, textvariable=var, text=text, font=F(size, weight), fg=fg,
                        bg=bg or CARD, anchor=anchor, justify="left", **kw)

    # header
    head = tk.Frame(root, bg=BG); head.pack(fill="x", padx=14, pady=(10, 4))
    tk.Label(head, text="MC02 履带后腿联合爬坡 · 电脑遥控", font=F(19, "bold"), fg=FG, bg=BG).pack(side="left")
    conn_var = tk.StringVar(value="● SWD 连接中…")
    conn_lbl = tk.Label(head, textvariable=conn_var, font=F(11, "bold"), fg=WARN, bg=BG)
    conn_lbl.pack(side="right")

    # mode switch bar (top)
    mbar = card(root); mbar.pack(fill="x", padx=14, pady=4)
    toprow = tk.Frame(mbar, bg=CARD); toprow.pack(fill="x", padx=12, pady=(8, 4))
    tk.Label(toprow, text="模式选择（解锁前按 1/2/4/5 或点击）", font=F(11, "bold"), fg=FG, bg=CARD).pack(side="left")
    mode_btns = {}
    for g, name in ((1, "1 平地四轮"), (2, "2 履带+后腿手动"), (4, "4 伸腿后行走"), (5, "5 爬坡联合")):
        b = tk.Button(toprow, text=name, font=F(11, "bold"), bg=CARD2, fg=MUTED,
                      activebackground=GEAR_COLOR[g], activeforeground="white", relief="flat",
                      bd=0, padx=14, pady=7, takefocus=0, cursor="hand2",
                      command=lambda gg=g: (select_mode(gg), keep_focus()))
        b.pack(side="left", padx=(8, 0))
        mode_btns[g] = b
    row = tk.Frame(mbar, bg=CARD); row.pack(fill="x", padx=12, pady=(2, 4))
    mode_var = tk.StringVar(value="模式  --")
    stage_var = tk.StringVar(value="阶段  --")
    state_var = tk.StringVar(value="未连接")
    state_lbl = tk.Label(row, textvariable=state_var, font=F(12, "bold"), fg=FG, bg="#263445", padx=12, pady=4)
    state_lbl.pack(side="right")
    tk.Label(row, textvariable=mode_var, font=F(14, "bold"), fg=BLUE, bg=CARD).pack(side="left")
    tk.Label(row, text="  ·  ", font=F(14, "bold"), fg=MUTED, bg=CARD).pack(side="left")
    tk.Label(row, textvariable=stage_var, font=F(14, "bold"), fg=FG, bg=CARD).pack(side="left")

    prog = tk.Frame(mbar, bg=CARD); prog.pack(fill="x", padx=12, pady=(0, 8))
    chips = []
    for i, txt in enumerate(WALK_STAGE_CHIPS):
        c = tk.Label(prog, text=txt, font=F(9, "bold"), fg=MUTED, bg=CARD2, padx=7, pady=3)
        c.pack(side="left", padx=(0 if i == 0 else 4, 0))
        chips.append(c)

    # info cards
    mid = tk.Frame(root, bg=BG); mid.pack(fill="x", padx=14, pady=4)
    mid.columnconfigure(0, weight=1); mid.columnconfigure(1, weight=1)
    c1 = card(mid, fill="both", expand=True); c1.grid(row=0, column=0, sticky="nsew", padx=(0, 4))
    c2 = card(mid); c2.grid(row=0, column=1, sticky="nsew", padx=(4, 0))
    tk.Label(c1, text="运行状态 / 保护", font=F(11, "bold"), fg=FG, bg=CARD).pack(anchor="w", padx=12, pady=(8, 2))
    arm_var = tk.StringVar(); en_var = tk.StringVar(); wheel_var = tk.StringVar()
    fault_var = tk.StringVar(); key_var = tk.StringVar(value="当前输入：—")
    fault_lbl = None
    for v in (arm_var, en_var, wheel_var, fault_var):
        lb = label(c1, v, size=10); lb.pack(anchor="w", padx=12, pady=1, fill="x")
        if v is fault_var: fault_lbl = lb
    label(c1, key_var, size=10, fg=ACCENT).pack(anchor="w", padx=12, pady=(2, 8), fill="x")
    tk.Label(c2, text="当前设置", font=F(11, "bold"), fg=FG, bg=CARD).pack(anchor="w", padx=12, pady=(8, 2))
    gear_var = tk.StringVar(); speed_var = tk.StringVar(); torque_var = tk.StringVar()
    nom_var = tk.StringVar(); track_var = tk.StringVar()
    for v in (gear_var, speed_var, torque_var, nom_var, track_var):
        label(c2, v, size=10).pack(anchor="w", padx=12, pady=1, fill="x")

    # mode-specific key guide
    hcard = card(root); hcard.pack(fill="x", padx=14, pady=4)
    tk.Label(hcard, text="当前模式按键说明", font=F(11, "bold"), fg=FG, bg=CARD).pack(anchor="w", padx=12, pady=(8, 2))
    help_var = tk.StringVar(value=MODE_HELP[1])
    tk.Label(hcard, textvariable=help_var, font=F(10), fg="#c9d6e6", bg=CARD, justify="left", anchor="w").pack(
        fill="x", padx=12, pady=(0, 3))
    tk.Label(hcard, text=GENERAL_HELP, font=F(9), fg=MUTED, bg=CARD, justify="left", anchor="w").pack(
        fill="x", padx=12, pady=(0, 8))

    # action buttons
    btns = tk.Frame(root, bg=BG); btns.pack(fill="x", padx=14, pady=(2, 4))
    def mkbtn(text, bg, fg, fn, width=13):
        b = tk.Button(btns, text=text, font=F(11, "bold"), bg=bg, fg=fg, activebackground=bg,
                      activeforeground=fg, relief="flat", bd=0, padx=10, pady=7, width=width,
                      command=fn, takefocus=0, cursor="hand2")
        b.pack(side="left", padx=(0, 7))
        return b
    def keep_focus():
        try: root.focus_force()
        except Exception: pass

    # log card
    lcard = card(root); lcard.pack(fill="both", expand=True, padx=14, pady=(2, 8))
    tk.Label(lcard, text="状态日志", font=F(11, "bold"), fg=FG, bg=CARD).pack(anchor="w", padx=12, pady=(8, 2))
    log_frame = tk.Frame(lcard, bg=CARD); log_frame.pack(fill="both", expand=True, padx=12, pady=(0, 8))
    log_text = tk.Text(log_frame, height=11, bg="#0b1118", fg="#cfe0f2", insertbackground=FG,
                       font=(family, 10), relief="flat", bd=0, wrap="word")
    scroll = tk.Scrollbar(log_frame, command=log_text.yview, bg=CARD2)
    log_text.configure(yscrollcommand=scroll.set)
    scroll.pack(side="right", fill="y"); log_text.pack(side="left", fill="both", expand=True)
    log_text.configure(state="disabled")
    msg_var = tk.StringVar(value="就绪：先按 1/2/4/5 选模式（未解锁才可切），再按 T 解锁；按住空格+方向/RF 运动。")

    def log(msg):
        try:
            log_text.configure(state="normal")
            log_text.insert("end", f"[{time.strftime('%H:%M:%S')}] {msg}\n")
            # keep log bounded
            if int(log_text.index('end-1c').split('.')[0]) > 400:
                log_text.delete("1.0", "101.0")
            log_text.see("end")
            log_text.configure(state="disabled")
        except Exception:
            pass

    def say(msg, do_log=True):
        msg_var.set(msg)
        if do_log: log(msg)

    # key handling state
    KEY_BITS = {"w": K_W, "s": K_S, "a": K_A, "d": K_D, "q": K_Q, "e": K_E, "r": K_R, "f": K_F,
                "space": K_SPACE, "shift_l": K_SHIFT, "shift_r": K_SHIFT,
                "control_l": K_CTRL, "control_r": K_CTRL}
    KEY_BITS_STEP5 = {"w": K_W, "s": K_S, "left": K_A, "right": K_D, "q": K_Q, "v": K_E,
                      "r": K_R, "down": K_F, "space": K_SPACE, "shift_l": K_SHIFT, "shift_r": K_SHIFT,
                      "control_l": K_CTRL, "control_r": K_CTRL}
    KEY_NAMES = {"w": "W", "s": "S", "a": "A", "d": "D", "q": "Q", "e": "E", "r": "R", "f": "F",
                 "left": "左箭头", "right": "右箭头", "down": "下箭头", "v": "V",
                 "space": "空格", "shift_l": "Shift", "shift_r": "Shift", "control_l": "Ctrl", "control_r": "Ctrl"}
    ALL_KEY_SYMS = set(KEY_BITS) | set(KEY_BITS_STEP5) | set(STAGE_KEY_CODES)
    pressed = set(); pending_release = {}; g_down = {"v": False}; g_once = {"v": False}
    closing = {"v": False}; last_st = {"d": None}; conn_err = {"v": False}

    def step_mode5():
        return STEP_BUILD and ri.step_proto and ri.gear == 5

    def key_bits_map():
        return KEY_BITS_STEP5 if step_mode5() else KEY_BITS

    def refresh_help():
        if STEP_BUILD and ri.gear == 5:
            help_var.set(STEP_HELP_5)
        else:
            help_var.set(MODE_HELP.get(ri.gear, MODE_HELP[1]))

    def apply_keys():
        bits = 0
        kmap = key_bits_map()
        for sym in pressed:
            b = kmap.get(sym)
            if b: bits |= b
        ri.keys = bits
        names = []
        if step_mode5():
            for sym in ("w", "s", "left", "right", "q", "v", "r", "down"):
                if sym in pressed: names.append(KEY_NAMES[sym])
            for sym in STAGE_KEY_CODES:
                if sym in pressed: names.append("阶段" + sym.upper())
        else:
            if K_SPACE in [KEY_BITS.get(x) for x in pressed]: names.append("空格")
            for sym in ("w", "s", "a", "d", "q", "e", "r", "f"):
                if sym in pressed: names.append(KEY_NAMES[sym])
        for sym in ("space", "shift_l", "shift_r", "control_l", "control_r"):
            if sym in pressed and KEY_NAMES[sym] not in names: names.append(KEY_NAMES[sym])
        if ri.dx: names.append(f"鼠标dx={ri.dx}")
        key_var.set("当前输入：" + (" + ".join(names) if names else "—"))

    def cancel_release(sym):
        job = pending_release.pop(sym, None)
        if job is not None:
            try: root.after_cancel(job)
            except Exception: pass

    def finalize_release(sym):
        pending_release.pop(sym, None)
        if sym not in pressed: return
        pressed.discard(sym)
        if sym == "g": g_down["v"] = False
        apply_keys()

    def clear_local_input(msg="窗口失焦：按键/鼠标/ARM 已清空 → 板端将进入 SAFE_HOLD"):
        for sym in list(pending_release): cancel_release(sym)
        pressed.clear(); g_down["v"] = False; g_once["v"] = False
        ri.focus_lost(); apply_keys()
        say(msg)

    def select_mode(g):
        st = last_st["d"]
        if ri.armed or (st is not None and st.get("armed")):
            say(f"切换模式被拒：当前已解锁/ARMED，请先按 T 锁定")
            return
        if ri.set_gear(g):
            refresh_help()
            for gg, b in mode_btns.items():
                active = (gg == g)
                b.configure(bg=GEAR_COLOR[gg] if active else CARD2,
                            fg="white" if active else MUTED)
            if STEP_BUILD and g == 5:
                say(f"已选择 模式 5；⚠ {STEP_NOTICE}")
                log(f"界面提示: {STEP_NOTICE}")
            else:
                say(f"已选择 模式 {g}；按键说明已更新")
        else:
            say("切换模式被拒")

    def change_speed(d):
        if ri.set_speed(ri.speed_idx + d):
            say(f"速度档 {ri.speed_idx} = {SPEEDS[ri.speed_idx]:.2f} rad/s（解锁前可调）")
        else:
            say("已解锁禁止调速度档，请先 T 锁定")

    def change_torque(d):
        if ri.set_torque(ri.torque_idx + d):
            lims = torque_limits(STEP_BUILD, ri.gear)
            say(f"限矩档 {ri.torque_idx} = {lims[ri.torque_idx]:.1f} N·m/侧（解锁前可调）")
        else:
            say("已解锁禁止调限矩档，请先 T 锁定")

    def toggle_arm():
        if ri.press_arm_toggle():
            say("ARM 已解锁：按住空格+对应模式的方向/腿键运动；松开空格=安全暂停")
        else:
            if ri.armed:  # was armed -> now locked
                clear_local_input("ARM 已锁定/关停 → 板端安全保持")
            else:
                say("解锁被拒：必须先松开所有动作键和鼠标，保持中立（T 不能带杆解锁）")

    def on_key_press(e):
        sym = e.keysym.lower()
        cancel_release(sym)
        if sym in pressed: return
        if sym in ("x", "escape"):
            do_estop(exit_after=True); return
        if sym == "t":
            pressed.add(sym); toggle_arm(); return
        if sym in ("1", "2", "4", "5"):
            pressed.add(sym); select_mode(int(sym)); return
        if sym in ("bracketleft", "bracketright"):
            pressed.add(sym); change_speed(1 if sym == "bracketright" else -1); return
        if sym in ("minus", "equal", "plus"):
            pressed.add(sym); change_torque(1 if sym in ("equal", "plus") else -1); return
        if sym == "g":
            pressed.add(sym); g_down["v"] = True; return
        if sym == "z":
            pressed.add(sym); do_reset(); return
        if sym == "c":
            pressed.add(sym); do_imu_zero(); return
        # TASK-027第11节：step构建模式5专用键位
        if sym in STAGE_KEY_CODES and step_mode5():
            pressed.add(sym)
            others = [x for x in pressed if x in STAGE_KEY_CODES and x != sym]
            if others:
                ri.stage_pending.clear()
                ri.queue_stage(STAGE_KEY_CONFLICT)
                say("阶段键冲突：已发送CONFLICT，保持当前支撑，请松开后重新选择阶段")
            else:
                code = STAGE_KEY_CODES[sym]
                ri.queue_stage(code)
                names = {1: "A 对正", 2: "B 接触与抬升", 4: "D 前移", 5: "E 转移支撑", 6: "F 登顶"}
                say(f"阶段选择请求 {names.get(code, code)}（单按字母不产生运动，按住空格+方向/腿键才动作）")
            apply_keys(); return
        if sym in ALL_KEY_SYMS:
            pressed.add(sym)
            apply_keys()

    def on_key_release(e):
        sym = e.keysym.lower()
        if sym not in pressed: return
        cancel_release(sym)
        if step_mode5() and sym in STAGE_KEY_CODES:
            pressed.discard(sym); apply_keys(); return
        if sym in ALL_KEY_SYMS or sym == "g":
            pending_release[sym] = root.after(45, lambda s=sym: finalize_release(s))
        else:
            pressed.discard(sym)

    def on_mouse_down(e): on_mouse_down.last = e.x

    def on_mouse_move(e):
        last = getattr(on_mouse_move, "last", None)
        if last is None: last = getattr(on_mouse_down, "last", None)
        if last is not None:
            dx = int(e.x - last)
            if dx: ri.mouse_dx(dx)
        on_mouse_move.last = e.x
        apply_keys()

    def on_mouse_up(_e):
        on_mouse_down.last = None; on_mouse_move.last = None

    def on_focus_out(_e=None):
        try:
            w = root.focus_get()
            if w is not None and str(w).startswith(str(root)) and str(w) != str(root):
                return
        except Exception:
            pass
        clear_local_input()

    def do_estop(exit_after=False):
        clear_local_input("急停：已撤销全部运动许可 → 板端 SAFE_HOLD")
        try:
            link.send_command(2)
            log("已发送 急停命令" + ("(X/Esc，退出)" if exit_after else "(急停按钮)"))
        except Exception as exc:
            say(f"急停命令发送失败: {exc}")
        if exit_after:
            closing["v"] = True
            root.destroy()
        else:
            root.after(50, keep_focus)

    def do_reset():
        if not messagebox.askyesno("复位/失能确认",
                                   "复位会失能后腿关节与轮组，车辆可能回落！\n"
                                   "请确认已用外部托架/木块可靠承托。\n\n继续复位/失能？", parent=root):
            return
        clear_local_input("复位/失能：已清输入 → 发送 Z 命令")
        try:
            link.send_command(1)
            log("已发送 复位/失能(Z)，等待板端失能/ACK")
        except Exception as exc:
            say(f"复位命令发送失败: {exc}")
        root.after(50, keep_focus)

    def do_imu_zero():
        if ri.armed:
            say("已解锁禁止C重置IMU；请先按T锁定")
            return
        if not messagebox.askyesno("陀螺仪零位标定",
                                   "请确认车辆静止、车架处于已知水平状态（pitch/roll/yaw 当前位作为零位）。\n继续标定？",
                                   parent=root):
            return
        try:
            link.send_command(3)
            log("已发送 陀螺仪零位(C) 命令：记录当前 pitch/roll/yaw 为零位")
            say("已发送陀螺仪零位标定")
        except Exception as exc:
            say(f"IMU 零位命令发送失败: {exc}")
        root.after(50, keep_focus)

    def close_window():
        if closing["v"]: return
        closing["v"] = True
        clear_local_input("关闭遥控：撤销输入/ARM → 板端将 SAFE_HOLD")
        root.destroy()

    def tick():
        try:
            confirm_held = g_down["v"] or g_once["v"]
            g_once["v"] = False
            w, cfg = ri.encode(confirm_held=confirm_held)
            link.write_frame(w, cfg)
            s = link.read_status()
            st = decode_status(s)
            last_st["d"] = st
            try:
                stage_info = link.read_stage_info()
                power_info = link.read_power_info()
            except Exception:
                stage_info = 0; power_info = 0
            sinfo = decode_stage_info(stage_info)
            pinfo = decode_power_info(power_info)
            try:
                diag = link.read_diag()
            except Exception:
                diag = 0
            diag_ver = (diag >> 24) & 0xFF
            diag_ok = (diag_ver == 0x33)
            gate_i = diag & 0x0F
            gate_s = GATE_CN[gate_i] if gate_i < len(GATE_CN) else "?"
            power_valid = bool((diag >> 4) & 1)
            lp_i = (diag >> 5) & 0x0F
            lp_s = LP_CN[lp_i] if lp_i < len(LP_CN) else "?"
            power_scale = ((diag >> 9) & 0x7F) / 100.0
            lp_fault = bool((diag >> 16) & 1)
            hold_expired = bool((diag >> 17) & 1)
            hold_req = bool((diag >> 18) & 1)
            wheel_ready = bool((diag >> 19) & 1)
            virtual_power = bool((diag >> 20) & 1)
            # CODEX-038：诊断字需版本匹配(0x33)；旧固件seq=0按旧协议，不误显示新字段
            walk_diag = diag_ok and st["mode"] in ("WHEEL", "WALK")
            if walk_diag and getattr(tick, "prev_gate", None) != (st["mode"], gate_s, power_valid, lp_s):
                tick.prev_gate = (st["mode"], gate_s, power_valid, lp_s)
                if gate_s != "OK" or not power_valid or virtual_power or st["mode"] == "WALK":
                    pwr_txt = "虚拟(非实测)" if virtual_power else ("有效" if power_valid else "无效")
                    log(f"行走诊断: 门禁={gate_s} 功率={pwr_txt}"
                        f"({power_scale:.2f}) 腿={lp_s}{' FAULT' if lp_fault else ''}"
                        f" 保持={'超时' if hold_expired else ('开' if hold_req else '关')}"
                        f" 驻车建立={'是' if wheel_ready else '否'}")
            if conn_err["v"]:
                conn_err["v"] = False; log("SWD 通信恢复正常")
            conn_var.set("● SWD 已连接"); conn_lbl.configure(fg=OK)
            mode_txt = "模式  " + MODE_CN.get(st["mode"], st["mode"])
            if STEP_BUILD and (st["mode"] == "CLIMB" or (not st["armed"] and ri.gear == 5)):
                mode_txt += " · ⚠ 模式5临时取消50 W限功率"
            mode_var.set(mode_txt)
            cn_map = STAGE_CN_STEP if (STEP_BUILD and (st["mode"] == "CLIMB" or (not st["armed"] and ri.gear == 5))) else STAGE_CN
            stage_txt = cn_map.get(st["stage"], st["stage"])
            if STEP_BUILD and st["mode"] == "CLIMB" and sinfo["result"] != 0:
                stage_txt += f"  [{sinfo['result_name']}"
                if sinfo["result"] in (3, 5):
                    stage_txt += f":{sinfo['reject_name']}"
                stage_txt += f" {sinfo['latency_ms']}ms]"
            stage_var.set(stage_txt)
            if STEP_BUILD and st["mode"] == "CLIMB":
                if getattr(tick, "prev_mode_climb", None) != "CLIMB":
                    tick.prev_mode_climb = "CLIMB"
                    log(f"进入模式5: {STEP_NOTICE}")
                res_key = (sinfo["seq"], sinfo["result"], sinfo["reject"], sinfo["req"])
                if res_key != getattr(tick, "prev_stage_info", None):
                    tick.prev_stage_info = res_key
                    if sinfo["result"] != 0:
                        req_txt = {1: "A", 2: "B", 4: "D", 5: "E", 6: "F", 7: "CONFLICT", 15: "G"}.get(sinfo["req"], str(sinfo["req"]))
                        log(f"阶段请求结果: {sinfo['result_name']} 原因={sinfo['reject_name']} 请求={req_txt} 延迟={sinfo['latency_ms']}ms 当前阶段={st['stage']}")
            else:
                tick.prev_mode_climb = None
            if st["fault"] != "NONE":
                state_var.set("⚠ " + FAULT_CN.get(st["fault"], st["fault"])); state_lbl.configure(bg=ERR, fg="white")
            elif st["safe"]:
                state_var.set("SAFE_HOLD 支撑保持"); state_lbl.configure(bg=WARN, fg="#1b1b1b")
            elif not st["armed"]:
                state_var.set("OFF / 未解锁"); state_lbl.configure(bg="#263445", fg=MUTED)
            elif st["paused"]:
                state_var.set("PAUSED 安全暂停"); state_lbl.configure(bg=WARN, fg="#1b1b1b")
            else:
                state_var.set("ARMED / 运动许可" if st["held"] else "ARMED / 空格未按")
                state_lbl.configure(bg=OK if st["held"] else "#245a3a", fg="white")
            if st["mode"] == "WALK":
                order, labels = WALK_STAGE_ORDER, WALK_STAGE_CHIPS
            elif STEP_BUILD:
                order, labels = STAGE_ORDER, STAGE_CHIPS_STEP
            else:
                order, labels = STAGE_ORDER, STAGE_CHIPS
            idx = order.index(st["stage"]) if st["stage"] in order else -1
            for i, ch in enumerate(chips):
                ch.configure(text=labels[i] if i < len(labels) else "",
                             bg=ACCENT if (i == idx and st["mode"] in ("CLIMB", "WALK")) else CARD2,
                             fg="white" if (i == idx and st["mode"] in ("CLIMB", "WALK")) else MUTED)
            # 模式按钮高亮（当前选中的 gear；若已解锁实际模式可能不同）
            for gg, b in mode_btns.items():
                active = (gg == ri.gear)
                b.configure(bg=GEAR_COLOR[gg] if active else CARD2, fg="white" if active else MUTED)
            arm_var.set(f"ARM 解锁: {'是' if st['armed'] else '否'}    空格许可: {'是' if st['held'] else '否'}")
            en_var.set(f"履带使能: {'开' if st['trk_en'] else '关'}    后腿使能: {'开' if st['leg_en'] else '关'}")
            wheel_var.set(f"轮组模式: {WHEEL_CN.get(st['wheel_mode'], '?')}    轮组故障: {'有' if st['wheel_fault'] else '无'}"
                          + (f"    门禁={gate_s} 功率={'虚拟(非实测)' if virtual_power else ('有效' if power_valid else '无效')}({power_scale:.2f})"
                             f" 腿={lp_s}{' 故障' if lp_fault else ''}"
                             + (" 保持超时(仅可回落)" if hold_expired else (" 驻车保持已选" if hold_req else ""))
                             if walk_diag else ""))
            if STEP_BUILD and (st["mode"] == "CLIMB" or (not st["armed"] and ri.gear == 5)):
                pv = pinfo["valid"]
                if not pv:
                    pwr_txt = "未知(缺测)"
                elif pinfo["virtual"]:
                    pwr_txt = "虚拟(非实测)"
                else:
                    pwr_txt = "有效"
                flags = []
                if pinfo["over_limit"]: flags.append("超50W")
                if pinfo["over_work"]: flags.append("超工作目标")
                if pinfo["measurement_conflict"]: flags.append("测量冲突")
                if not pinfo["fresh"] and pinfo["measurement_present"]: flags.append("过期")
                wheel_var.set(wheel_var.get() +
                    f" | 功率={pwr_txt} 建议缩放={pinfo['advised_scale']:.2f} 实际输出={pinfo['actual_scale']:.2f}"
                    + (" 旁路=模式5临时取消50W" if pinfo["bypass"] else "")
                    + (" " + ",".join(flags) if flags else ""))
            if st["fault"] != "NONE":
                fault_var.set(f"保护锁存: {st['fault']} — {FAULT_CN.get(st['fault'], '')}（SAFE_HOLD；需外部承托后 Z 复位）")
                fault_lbl.configure(fg=ERR)
            elif st["safe"]:
                fault_var.set("安全保持 SAFE_HOLD：腿保持/轮HOLD/履带停（需点窗口按 T 解锁恢复）")
                fault_lbl.configure(fg=WARN)
            elif walk_diag and gate_s != "OK":
                fault_var.set(f"行走门禁: {gate_s}（禁止主动行走；功率无效时需先标定/接入有效测量）")
                fault_lbl.configure(fg=WARN)
            else:
                fault_var.set("保护: 无故障")
                fault_lbl.configure(fg=OK)
            sp = SPEEDS[ri.speed_idx]
            torque_mode_id = st["mode"] if st["mode"] != "OFF" else ri.gear
            lims = torque_limits(STEP_BUILD, torque_mode_id)
            trq = lims[ri.torque_idx]
            gear_var.set(f"档位: {ri.gear} — {GEARS[ri.gear]}" + ("（已锁存）" if ri.armed else "（未锁）"))
            speed_var.set(f"速度档: {ri.speed_idx} = {sp:.2f}（0..6: 0.2..3.0 rad/s）")
            torque_var.set(f"限矩档: {ri.torque_idx} = {trq:.1f} N·m" + ("/侧" if torque_mode_id in (5, "CLIMB") else "") +
                           (f"（step模式5档表）" if STEP_BUILD and torque_mode_id in (5, "CLIMB") else ""))
            nom_var.set(f"麦轮名义线速: Ctrl {sp*0.30*0.3:.2f} / 普通 {sp*0.30*0.6:.2f} / Shift {sp*0.30:.2f} m/s")
            track_var.set(f"履带目标: 普通 {sp*0.6:.2f} / Shift {sp:.2f} rad/s")
            # 状态变化写入日志
            key_state = (st["mode"], st["stage"], st["fault"], st["end"], st["safe"], st["paused"],
                         st["armed"], st["held"], st["trk_en"], st["leg_en"], st["wheel_mode"], st["wheel_fault"])
            if key_state != tick.prev_state:
                tick.prev_state = key_state
                log("状态: 模式=%s 阶段=%s 故障=%s 结束=%s%s 解锁=%d 空格=%d 履带=%d 后腿=%d 轮组=%s%s" % (
                    st["mode"], st["stage"], st["fault"], st["end"],
                    " SAFE_HOLD" if st["safe"] else (" PAUSED" if st["paused"] else ""),
                    st["armed"], st["held"], st["trk_en"], st["leg_en"],
                    WHEEL_CN.get(st["wheel_mode"], "?"), " 轮组故障" if st["wheel_fault"] else ""))
            apply_keys()
        except Exception as exc:
            conn_var.set("● SWD 通信错误"); conn_lbl.configure(fg=ERR)
            if not conn_err["v"]:
                conn_err["v"] = True; log("通信错误: " + str(exc))
            clear_local_input("通信错误：输入已清空")
        root.after(25, tick)
    tick.prev_state = None

    def btn_T(): toggle_arm(); keep_focus()
    def btn_G():
        g_once["v"] = True
        if STEP_BUILD and ri.gear == 5:
            say("已发送G单次结束确认（仅F阶段，双后轮登顶停稳且中立时有效）")
        else:
            say("已发送单次 G 确认（需空格按住、方向键中立、履带停稳）")
        keep_focus()
    def btn_E(): do_estop()
    def btn_Z(): do_reset()
    def btn_X(): do_estop(exit_after=True)

    mkbtn("解锁/锁定  T", "#1f6feb", "white", btn_T, 13)
    mkbtn("结束确认  G(仅F)" if STEP_BUILD else "阶段确认  G", "#2d7d46", "white", btn_G, 13)
    mkbtn("急停(按钮/X/Esc)", "#d35400", "white", btn_E, 15)
    mkbtn("复位/失能  Z", "#b02a37", "white", btn_Z, 13)
    mkbtn("陀螺仪零位 C(未解锁)", "#6c5ce7", "white", do_imu_zero, 15)
    mkbtn("急停退出 X/Esc", "#3b4a5a", "white", btn_X, 12)

    bottom = tk.Label(root, textvariable=msg_var, font=F(10), fg=MUTED, bg=BG, anchor="w")
    bottom.pack(fill="x", padx=16, pady=(0, 6))

    root.bind("<KeyPress>", on_key_press)
    root.bind("<KeyRelease>", on_key_release)
    root.bind("<FocusOut>", on_focus_out)
    root.bind("<B1-Motion>", on_mouse_move)
    root.bind("<B3-Motion>", on_mouse_move)
    root.bind("<ButtonPress-1>", on_mouse_down)
    root.bind("<ButtonPress-3>", on_mouse_down)
    root.bind("<ButtonRelease-1>", on_mouse_up)
    root.bind("<ButtonRelease-3>", on_mouse_up)
    root.protocol("WM_DELETE_WINDOW", close_window)
    refresh_help()
    for gg, b in mode_btns.items():
        b.configure(bg=GEAR_COLOR[gg] if gg == ri.gear else CARD2,
                    fg="white" if gg == ri.gear else MUTED)
    root.after(80, lambda: (root.focus_force(), say("窗口已获取焦点：先选模式 1/2/4/5 再按 T 解锁", do_log=False)))
    log("GUI 启动：SWD 邮箱连接已建立；等待板端状态…")
    if STEP_BUILD:
        log("固件识别: step_can2_no_50w (config 0xB8; 模式5 A/B/D/E/F新键位; 最高档4.0N·m/侧)")
        log(f"⚠ 界面提示: {STEP_NOTICE}")
    root.after(25, tick)
    root.mainloop()
    ri.focus_lost()
    try:
        w, cfg = ri.encode(confirm_held=False)
        link.write_frame(w, cfg)
    except Exception:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", default=str(DEFAULT_ELF))
    ap.add_argument("--dap", default=None)
    ap.add_argument("--status", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        test_remote_input()
        print("ok remote input selftest"); return
    if not a.dap:
        raise SystemExit("需要 --dap 序列号尾号/完整序列号")
    with CmSwd(a.elf, a.dap) as link:
        if a.status:
            print(status_text(link.read_status())); return
        run_gui(link)


def test_remote_input():
    ri = RemoteInput()
    assert ri.press_arm_toggle()       # 中立解锁
    ri.key_down(K_W)
    w, cfg = ri.encode()
    assert w & K_ARM and w & K_W
    ri.focus_lost()
    assert not ri.armed and ri.keys == 0
    ss = RemoteInput(); ss.key_down(K_W)
    assert not ss.press_arm_toggle()   # 带动作键拒绝解锁
    ss.key_up(K_W); assert ss.press_arm_toggle()
    w1, _ = ss.encode(False); w2, _ = ss.encode(False)
    assert ((w1 >> 24) & 0xFF) != ((w2 >> 24) & 0xFF)
    # G 上升沿一次
    w3, _ = ss.encode(True); w4, _ = ss.encode(True)
    assert (w3 & K_CONFIRM) and not (w4 & K_CONFIRM)
    ss.key_down(K_SPACE); ss.key_down(K_S)
    w5, _ = ss.encode(False)
    assert (w5 & K_SPACE) and (w5 & K_S) and ((w5 >> 24) & 0xFF) == 5
    # TASK-033：模式4可选、状态解码区分行走/爬坡阶段
    r4 = RemoteInput(); assert r4.set_gear(4) and r4.gear == 4
    st_walk = decode_status(4 | (4 << 3) | (1 << 15))
    assert st_walk["mode"] == "WALK" and st_walk["stage"] == "W_FULL"
    st_climb = decode_status(5 | (6 << 3))
    assert st_climb["mode"] == "CLIMB" and st_climb["stage"] == "DONE"
    # TASK-027第9-11节：step协议0xB8、阶段请求config保留位单次帧、4.0限矩显示/解码
    rs = RemoteInput(gear=5, cfg_ver=CFG_VER_STEP)
    assert ((rs.config_word() >> 24) & 0xFF) == CFG_VER_STEP
    assert rs.press_arm_toggle()
    rs.queue_stage(2)  # B
    w1, c1 = rs.encode(); w2, c2 = rs.encode(); w3, c3 = rs.encode()
    assert ((c1 >> 6) & 7) == 2 and ((c2 >> 6) & 7) == 2 and ((c3 >> 6) & 7) == 0
    assert ((c1 >> 9) & 0x7F) == 1 and ((c2 >> 9) & 0x7F) == 1 and ((c3 >> 9) & 0x7F) == 1
    rs.queue_stage(4)  # D
    w4, c4 = rs.encode()
    assert ((c4 >> 6) & 7) == 4 and ((c4 >> 9) & 0x7F) == 2
    rs.focus_lost()
    assert not rs.armed and not rs.stage_pending and rs.stage_req_code == 0
    si = decode_stage_info(3 | (7 << 3) | (5 << 7) | (12 << 15) | (2 << 23))
    assert si["result"] == 3 and si["result_name"] == "REJECTED"
    assert si["reject_name"] == "KEYS_HELD" and si["latency_ms"] == 12 and si["req"] == 2
    pi = decode_power_info(1 | (1 << 1) | (3 << 3) | (83 << 16) | (100 << 24))
    assert pi["valid"] and pi["bypass"] and pi["over_limit"]
    assert abs(pi["advised_scale"] - 0.83) < 1e-6 and abs(pi["actual_scale"] - 1.0) < 1e-6
    assert torque_limits(True, 5) == [0.5, 1.0, 1.5, 4.0]
    assert torque_limits(True, 2) == [0.5, 1.0, 1.5, 2.0]
    assert torque_limits(False, 5) == [0.5, 1.0, 1.5, 2.0]


if __name__ == "__main__":
    # 修正 status_text 中的意外字符（保持语法安全）
    main()
