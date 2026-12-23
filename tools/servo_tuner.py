#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""总线舵机调试台（串口上位机）

链路
    本程序 → USB 串口 → ESP32 的 UART0 (esp_console REPL) → I2C → PY32 从机
    ★不改任何固件：只发 ESP32 已有的 `svo` 命令并解析它的回显。

功能
    · 5 个关节：目标角度滑块 / 输入 / 微调 / 松开（svo t、svo relax）
    · 实时回读 T / P / ADC / DUTY / 堵转 / POS_VALID（svo st，300ms 轮询）
    · 逐关节运动范围：每行一组 [下限..上限] + [写限位]，滑块两端各标一个数字；
      拖到头 / 手输越界都会被夹住；写下去就是从机软限位（0xB0/0xC0），并自动存 NVS
    · 逐关节标定读写：ADC 段、角度段、软限位（svo cal）
    · 一键把当前 ADC 码填进标定框（标定时用）
    · CAL_FLAGS 读写、CAL_RESET、RESYNC（svo calflags / calreset / resync）
    · 开环测试、方向翻转、清堵转（svo ol / olclear / dir / clr）
    · J1~J4 一键取反（实测这四路电机极性反了，见 FLIP_MASK_J14）
    · 舵机 +5V 通断开关（svo pwr → ESP32 的 IO42 控制 U10 P-MOS）
    · 从机 v1.6 起自带两道保护（界面无需操作）：目标夹紧到碳膜段安全区、
      位置掉出碳膜段时自动回拉 —— 所以"转到两端就卡死、只能手拨"不会再出现
    · 3D 模型：右上[3D 模型]打开浏览器查看器（view3d.py），可拖入 STEP/STL 拖着看

用法
    python servo_tuner.py                  # 打开界面，手动选串口
    python servo_tuner.py --port COM33     # 直接连接
    python servo_tuner.py --auto           # 自动挑一个 USB 串口并连接（跳过蓝牙口）
    python servo_tuner.py --list           # 列出串口后退出
    python servo_tuner.py --selftest       # 只跑解析器自测（不需要硬件）

为什么能直接解析文本
    ESP32 的 REPL 与 ESP_LOG 共用同一个串口，日志会插在命令回显之间。
    本程序靠"行首特征"解析（如 `J3  175.1 ...` / `J5 标定：ADC ...`），
    日志行不匹配这些特征，所以不会干扰解析；界面"日志"页会如实显示它们。

注意
    · 串口独占：烧写工具、idf.py monitor、串口助手必须先退出，否则 PermissionError。
    · 从机自己是 RAM，不保存标定；但 v1.6 起 ESP32 会在 `svo cal` 写成功后【自动存 NVS】，
      并在每次上线（开机 / 重连 / 开 5V / 从机 IWDG 复位）自动重新下发 ⇒ 标定一次即可。
      万一 NVS 也被清掉，从机回出厂默认（200/3900 ↔ 0~360°，限位 0..360 = 不设防）。
    · 舵机 +5V（v2 板）：DC 5V 适配器直供 → IO42 切 U10 P-MOS → +5V_SERVO。
      本界面的开关就是这一路；断电后从机仍靠 +3V3 活着、I2C 继续应答，
      所以能从界面直接再上电（不需要拔线）。
      ★v2 起 IO40 不再是 TPS61088 的 5V 总使能，改为从机 PA5 的事件中断
        （SERVO_INT，开漏低有效）。本程序走 300ms 轮询，不依赖这根线。
"""

import argparse
import json
import os
import queue
import re
import subprocess
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:                      # --selftest 在没装 pyserial 时也能跑
    serial = None
    list_ports = None

try:
    import tkinter as tk
    from tkinter import ttk, messagebox
except ImportError:
    tk = None
    ttk = None
    messagebox = None

APP_TITLE = '总线舵机调试台'
JOINTS = 5
BAUD = 115200
POLL_MS = 300                 # 状态轮询周期
SEND_THROTTLE = 0.12          # 拖动滑块时的最小下发间隔（秒）
MAX_LOG_LINES = 800
MONO = ('Consolas', 11)

# ============================================================================
# 舵机编号 ↔ 物理关节
# ============================================================================
# ★这张表是实测出来的（板子丝印的 J1~J5 与身体部位没有对应关系）：
#     J3 = 头部旋转（0~360 → 头的左右转动）
#     J5 = 左臂开合（往左张开 / 往右闭合）
#     J2 = 左臂旋转（0 = 向上抬臂，360 = 向下落臂）★与 J4 相反
#     J1 = 右臂开合（往右张开 / 往左闭合）
#     J4 = 右臂旋转（0 = 向下落臂，360 = 向上抬臂）
# 界面上按【位置】摆滑块，不按编号排 —— 想调哪儿就往哪儿拖。
JOINT_ORDER = (3, 5, 2, 1, 4)
JOINT_INFO = {
    3: ('头部旋转', '左右拖 = 头左右转'),
    5: ('左臂开合', '往左张开 / 往右闭合'),
    2: ('左臂旋转', '往上抬臂 / 往下落臂'),
    1: ('右臂开合', '往右张开 / 往左闭合'),
    4: ('右臂旋转', '往上抬臂 / 往下落臂'),
}

# ★数值方向与"滑块方向"相反的关节：J2 左臂旋转实测是 0=抬、360=落，
#   而 J4 是 0=落、360=抬。直接按默认摆滑块会出现"往上拖，手臂反而往下走"。
#   这里用 ttk.Scale 的反向区间（from_=360, to=0）修正显示方向 ——
#   滑块的【取值】仍是真实角度，所以下发、回读、标定都不用做任何换算。
INVERTED_JOINTS = {2}

CANVAS_W = 880                 # 机器人视图画布
CANVAS_H = 320

# 机器人面向你时，它的"左臂"在你的右手边。这里按【你看到的方位】摆：
#   True  = J2/J5 那组放屏幕左边（默认，与"左臂侧"的说法一致）
#   装反了只是显示换边，不影响下发指令 —— 改这一个布尔值即可。
ARM_LEFT_ON_SCREEN_LEFT = True

# J1~J4 的电机极性相对电位器是反的（闭环会变成正反馈 → 跑飞），这四路的
# DIR_MASK 位应当是 1。与从机 servo_app.h 的 SERVO_MOTOR_DIR_MASK 保持一致。
FLIP_MASK_J14 = 0x0F

# ============================================================================
# 解析
# ============================================================================

RE_ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')

# ESP32 侧 cmd_svo() 在每次回显末尾打的哨兵：  ###END 0###
# ★这是本次回显的【结束标志】。没有它就只能靠"静默 80ms"猜，
#   而板上日志每 0.3~0.7s 一条，猜错的后果是等满 800ms 超时，
#   串行队列被堵住 → 拖动滑块要过半秒电机才动（2026-10-21 现场）。
RE_SENTINEL = re.compile(r'###END\s+(-?\d+)###')

# ESP-IDF 日志行：  I (711606) ui: alive ...
# 日志和 REPL 共用 UART0，这些行不该交给解析器。
RE_LOG = re.compile(r'(?:^|\s)[IWE]\s+\(\d+\)\s')

# 空闲归位： 空闲归位 = 120 秒（已保存）
#            空闲归位 = 120 秒（★未保存，设备里存的是 60 秒）
RE_AUTOHOME = re.compile(r'空闲归位\s*=\s*(\d+)\s*秒')
RE_AH_UNSAVED = re.compile(r'未保存.*?存的是\s*(\d+)\s*秒')

# 初始态：  J1  基本角 = 175.0 deg
RE_POSE_ITEM = re.compile(r'J(\d)\s+基本角\s*=\s*([\d.]+)\s*deg')
RE_NO_HOME = re.compile(r'还没有保存基本状态')

RE_ONLINE = re.compile(r'从机：在线')
RE_OFFLINE = re.compile(r'从机：.*离线')
RE_VERSION = re.compile(r'VERSION=0x([0-9A-Fa-f]+)')
RE_STATUS = re.compile(r'STATUS=0x([0-9A-Fa-f]+)')
RE_FAULT = re.compile(r'FAULT=0x([0-9A-Fa-f]+)')
RE_DIRMASK = re.compile(r'DIR_MASK\s*=\s*0x([0-9A-Fa-f]+)')   # 状态行无空格；svo dir 读回带空格
RE_CALFLAGS = re.compile(r'CAL_FLAGS\s*=\s*0x([0-9A-Fa-f]+)')

#   `svo pwr` 不带参数时： 用法：svo pwr <0|1>   当前舵机 5V = 开
RE_SERVO_PWR = re.compile(r'当前舵机\s*5V\s*=\s*(开|关)')

#   J1  175.1    174.8    1823        是       否    120
RE_JROW = re.compile(
    r'^\s*J([1-5])\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(\d+)\s+(\S+)\s+(\S+)\s+(-?\d+)')

#   J5 标定：ADC 200..3900 → 角度 0.0..360.0°   软限位 0.0..360.0°   CAL_FLAGS bit=1
RE_CAL = re.compile(
    r'J([1-5])\s*标定：ADC\s*(\d+)\.\.(\d+)\s*→\s*角度\s*(-?[\d.]+)\.\.(-?[\d.]+)°'
    r'\s*软限位\s*(-?[\d.]+)\.\.(-?[\d.]+)°')

STATUS_INITED = 0x01
STATUS_5V = 0x40
STATUS_POS_UNKNOWN = 0x80


def clamp_range(deg, lo, hi):
    """把角度夹进 [lo, hi]。lo > hi 时按交换后的区间处理（标定写反了也不至于卡死）。"""
    if lo > hi:
        lo, hi = hi, lo
    return max(lo, min(hi, float(deg)))

# 从机固件版本（= servo_app.h 的 SERVO_FW_VERSION）。
# ★从机升版本时这里必须跟着改，否则界面会一直显示"版本不符，期望 0x12"
#   这种误导性提示（2026-10-21 现场就是忘了同步：从机已经 0x16，界面还按 0x12 校验）。
EXPECT_FW = 0x18          # = servo_app.h 的 SERVO_FW_VERSION / bsp_servo.h 的 *_EXPECT
                          #   v1.8：+ PA5 INT 事件输出（0xCD/0xCE/0xCF），ADC 改 IN0..IN4


def strip_ansi(s):
    return RE_ANSI.sub('', s)


def parse_status(lines):
    """解析 `svo st` 的回显。返回 dict；没解析到任何有用内容时返回 None。"""
    out = {'online': None, 'version': None, 'status': None, 'fault': None,
           'dir_mask': None, 'joints': {}}
    got = False
    for raw in lines:
        ln = strip_ansi(raw)
        if RE_OFFLINE.search(ln):
            out['online'] = False
            got = True
            continue
        if RE_ONLINE.search(ln):
            out['online'] = True
            got = True
        for key, rx in (('version', RE_VERSION), ('status', RE_STATUS),
                        ('fault', RE_FAULT), ('dir_mask', RE_DIRMASK)):
            m = rx.search(ln)
            if m:
                out[key] = int(m.group(1), 16)
                got = True
        m = RE_JROW.match(ln)
        if m:
            out['joints'][int(m.group(1))] = {
                't': float(m.group(2)),
                'p': float(m.group(3)),
                'adc': int(m.group(4)),
                'pos_valid': '否' not in m.group(5),
                'stalled': '是' in m.group(6),
                'duty': int(m.group(7)),
            }
            got = True
    return out if got else None


def parse_cal(lines):
    """解析 `svo cal <j>` 的回显。返回 dict 或 None。"""
    for raw in lines:
        m = RE_CAL.search(strip_ansi(raw))
        if m:
            return {
                'joint': int(m.group(1)),
                'adc_min': int(m.group(2)), 'adc_max': int(m.group(3)),
                'deg_min': float(m.group(4)), 'deg_max': float(m.group(5)),
                'lim_min': float(m.group(6)), 'lim_max': float(m.group(7)),
            }
    return None


def parse_calflags(lines):
    for raw in lines:
        m = RE_CALFLAGS.search(strip_ansi(raw))
        if m:
            return int(m.group(1), 16)
    return None


def parse_dirmask(lines):
    """解析 DIR_MASK（`svo dir` 读回 或 `svo st` 状态行）。返回 int 或 None。"""
    for raw in lines:
        m = RE_DIRMASK.search(strip_ansi(raw))
        if m:
            return int(m.group(1), 16)
    return None


def parse_servo_pwr(lines):
    """解析 `svo pwr`（不带参数）的回显。返回 True(开) / False(关) / None。

    ★注意：它读的是 ESP32 侧的软件缓存（bsp_power_servo_is_on），不是引脚实测电平。
      bsp_power_enable_servo() 是无条件置位的，所以这里返回"开"不代表 IO42 真的对。
    """
    for raw in lines:
        m = RE_SERVO_PWR.search(strip_ansi(raw))
        if m:
            return m.group(1) == '开'
    return None


# ============================================================================
# 串口枚举
# ============================================================================

# 蓝牙虚拟口会混在串口列表里，而且按名字排序往往排在真串口前面
# （本机就有 COM3..COM10 八个蓝牙口排在 COM33 之前）。默认选中蓝牙口的话，
# 一按[连接]必然失败 —— 所以这里主动去挑 USB 转串口芯片。
_BT_HINT = ('bluetooth', 'bthenum', '蓝牙')
_USB_HINT = ('usb', 'ch340', 'ch341', 'cp210', 'ftdi', 'wch', 'silabs', 'prolific')


CFG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        'servo_tuner_prefs.json')


def load_prefs():
    """读界面偏好（目前只有"滑块反向"）。坏了就当作没有记录，绝不影响启动。"""
    try:
        with open(CFG_PATH, 'r', encoding='utf-8') as f:
            d = json.load(f)
        inv = d.get('invert') or {}
        return {int(k): bool(v) for k, v in inv.items()}
    except Exception:
        return {}


def save_prefs(invert_map):
    try:
        with open(CFG_PATH, 'w', encoding='utf-8') as f:
            json.dump({'invert': {str(k): bool(v) for k, v in invert_map.items()}},
                      f, ensure_ascii=False, indent=2)
    except Exception:
        pass                    # 目录只读也无所谓：只是下次启动回到默认方向


def pick_port():
    """自动挑一个"像 ESP32 用的"串口：优先 USB 转串口芯片，跳过蓝牙虚拟口。

    返回设备名（如 'COM33'）；一个都没有则返回 None。
    """
    if list_ports is None:
        return None
    others, usb = [], []
    for p in sorted(list_ports.comports(), key=lambda x: x.device):
        blob = ('%s %s %s' % (p.device, p.description or '', p.hwid or '')).lower()
        if any(k in blob for k in _BT_HINT):
            continue                        # 蓝牙虚拟口：跳过
        others.append(p.device)
        if any(k in blob for k in _USB_HINT):
            usb.append(p.device)
    if usb:
        return usb[0]
    return others[0] if others else None


# ============================================================================
# 串口链路
# ============================================================================

class ServoLink:
    """串口 + 命令串行化。

    所有命令丢进一个队列，由单个工作线程顺序执行 —— ESP32 的 REPL 没有
    "事务"概念，两条命令同时写下去，回显会互相穿插，解析必然出错。
    同一个 tag 的命令在队列里最多存在一条（拖动滑块时只保留最新值）。
    """

    def __init__(self, on_state=None):
        self._ser = None
        self._rx = queue.Queue()
        self._q = queue.Queue()
        self._tags = set()
        self._lock = threading.Lock()
        # send_raw() 发出去、还没被 _exec() 吃掉的哨兵条数。
        # ★这些哨兵混在接收流里，_exec 读到必须跳过，不能当成本次回显的结束。
        self._pending_sentinels = 0
        self._run = False
        self.port = None
        self.on_state = on_state

    @property
    def is_open(self):
        return self._ser is not None

    def open(self, port, baud=BAUD):
        self.close()
        if serial is None:
            raise RuntimeError('缺少 pyserial，请先执行: pip install pyserial')
        self._ser = serial.Serial(port=port, baudrate=baud, timeout=0.05,
                                  bytesize=8, parity='N', stopbits=1)
        try:
            # ★必须显式拉低 DTR/RTS —— pyserial 打开串口时默认把这两条拉【高】，
            #   而在带自动复位电路的板子上（CH340/CP210x 的 DTR→IO0、RTS→EN）：
            #       RTS = 1  →  EN 被拉低  →  **芯片一直被按在复位里**
            #       DTR = 1  →  IO0 被拉低 →  下载模式
            #   结果：串口能打开、能写，但板子【一个字节都不回话】—— 界面上就是
            #   "所有命令都解析失败"，非常容易被误判成"连不上/接线错/没烧写"。
            #   DTR=0 / RTS=0 才是"正常跑、别打扰它"，这也是 esptool 收尾时的状态。
            self._ser.dtr = False
            self._ser.rts = False
        except Exception:
            pass
        try:
            self._ser.reset_input_buffer()
        except Exception:
            pass
        self._run = True
        self.port = port
        while True:                       # 丢掉打开瞬间的积压
            try:
                self._rx.get_nowait()
            except queue.Empty:
                break
        for target in (self._read_loop, self._work_loop):
            threading.Thread(target=target, daemon=True).start()
        if self.on_state:
            self.on_state(True, port)

    def close(self):
        if self._ser is None:
            return
        self._run = False
        ser, self._ser = self._ser, None
        try:
            ser.close()
        except Exception:
            pass
        self.port = None
        if self.on_state:
            self.on_state(False, None)

    def submit(self, cmd, tag=None, callback=None, timeout=2.0, quiet=0.08):
        """异步下发。tag 非空时做队列去重（同 tag 只留最新一条）。

        ★timeout 从 0.8 提到 2.0：现在靠哨兵结束，正常几十毫秒就返回；
          这个值只在"命令丢了、哨兵永远不来"时兜底。
        """
        if self._ser is None:
            return False
        if tag:
            if tag in self._tags:
                return False
            self._tags.add(tag)
        self._q.put((cmd, tag, callback, timeout, quiet))
        return True

    def send_raw(self, cmd):
        """不进队列、不等回显，直接写串口。

        ★专给拖动滑块用。拖动是"覆盖式"命令：丢一条无所谓（下一条立刻覆盖），
          但绝不能排在 svo st 后面 —— 一条 svo st 含 8 个 I2C 事务 + 十几行输出，
          排在后面就是"拖一下、过半秒才动"。
        ★这些命令的哨兵会留在接收流里，_exec() 用 _pending_sentinels 计数跳过。
        """
        ser = self._ser
        if ser is None:
            return False
        try:
            with self._lock:
                ser.write((cmd + '\n').encode('utf-8'))
                ser.flush()
            self._pending_sentinels += 1
            return True
        except Exception:
            return False

    # ---- 内部 ----
    def _read_loop(self):
        while self._run:
            ser = self._ser
            if ser is None:
                break
            try:
                raw = ser.readline()
            except Exception:
                break
            if raw:
                self._rx.put(strip_ansi(raw.decode('utf-8', 'replace')).rstrip('\r\n'))

    def _work_loop(self):
        while self._run:
            try:
                cmd, tag, cb, timeout, quiet = self._q.get(timeout=0.1)
            except queue.Empty:
                continue
            if tag:
                self._tags.discard(tag)
            lines = self._exec(cmd, timeout, quiet)
            if cb:
                try:
                    cb(lines)
                except Exception:
                    pass

    def _exec(self, cmd, timeout, quiet):
        ser = self._ser
        if ser is None:
            return []

        # ★锁只包住"清积压 + 写"这一段。等待回显放在锁外 ——
        #   否则一次 svo st 的等待（最长 2s）会把 send_raw() 的拖动命令堵死。
        with self._lock:
            if self._pending_sentinels:
                # 刚拖动过：给在途的直写回显 30ms 到齐，再连同哨兵一起清掉，
                # 否则残留的 ###END 会被当成本次命令的结束标志。
                time.sleep(0.03)
            while True:                   # 发命令前清掉积压，保证看到的是本次回显
                try:
                    self._rx.get_nowait()
                except queue.Empty:
                    break
            self._pending_sentinels = 0   # 队列里那些直写命令的哨兵已经清掉了
            try:
                ser.write((cmd + '\n').encode('utf-8'))
                ser.flush()
            except Exception:
                return []

        lines = []
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                ln = self._rx.get(timeout=0.03)
            except queue.Empty:
                continue
            # ★帧尾哨兵：立刻收工。绝不能用"静默"判结束 ——
            #   板上日志插在回显中间就会把半截输出当成结束。
            if RE_SENTINEL.search(ln):
                if self._pending_sentinels > 0:
                    self._pending_sentinels -= 1   # 这是直写命令的哨兵，跳过
                    continue
                return lines
            if RE_LOG.search(ln):
                continue                  # 日志行不交给解析器
            lines.append(ln)

        # 超时仍没等到哨兵 = 命令没被 REPL 执行（多半是命令被截断成 Unrecognized）
        return lines


# ============================================================================
# 界面
# ============================================================================

class TunerApp:
    def __init__(self, root, port=None):
        self.root = root
        self.link = ServoLink(on_state=self._on_link_state)
        self.drag = {j: False for j in range(1, JOINTS + 1)}
        self.last_send = {j: 0.0 for j in range(1, JOINTS + 1)}
        self.rows = {}
        self.state = {}                   # j -> 最近一次状态
        self.cal_cache = {}               # j -> 最近一次读到的标定
        # 逐关节运动范围（= 从机软限位 0xB0/0xC0）。滑块区间、微调、手动输入全部受它约束，
        # 读到标定后会被真实值覆盖；没读到时先按 0~360 兜底。
        self.limits = {j: [0.0, 360.0] for j in range(1, JOINTS + 1)}
        self.lim_vars = {}                # j -> (下限 StringVar, 上限 StringVar)
        self.slider_geom = {}             # j -> (kind, x, y, length, invert)
        # 每路滑块的显示方向（True = 数值增大时手柄往反方向走）。
        # 现场总有几路"拖动方向和实际转动相反"，逐路可切；存在 prefs 里，下次启动照旧。
        self.invert = {j: (j in INVERTED_JOINTS) for j in range(1, JOINTS + 1)}
        self.invert.update({k: v for k, v in load_prefs().items()
                            if k in self.invert})
        self.lim_txt = {}                 # j -> (下限文字 id, 上限文字 id)
        self.port_var = tk.StringVar()
        self.info_var = tk.StringVar(value='未连接')
        self.record_poll = tk.BooleanVar(value=False)
        self.raw_echo = tk.BooleanVar(value=False)
        self.bad_polls = 0                # 连续"状态解析失败"的轮询次数
        self.servo_pwr_var = tk.BooleanVar(value=False)
        # 最近一次成功解析的状态（动画示教窗口的"示例"要拿它当基准姿态）
        self.last_st = None
        # 初始态 / 空闲归位的回读缓存
        self.ah_dev = None        # 设备当前生效的秒数
        self.ah_saved = None      # NVS 里存的秒数
        self._ah_inited = False   # 是否已用设备值初始化过输入框
        self._slow = 0            # 慢速回读计数（每 6 次轮询查一次归位设置）
        # 默认选中头部（J3）：先对着最大的、最容易观察的那一路调，手感最好
        self.sel_var = tk.StringVar(value='J3')

        root.title(APP_TITLE)
        root.minsize(960, 820)
        self._build()
        self._refresh_ports()
        root.protocol('WM_DELETE_WINDOW', self._on_close)
        if port:
            self.port_var.set(port)
            root.after(300, self._toggle_connect)
        root.after(POLL_MS, self._poll)

    # ---------------- 构建界面 ----------------
    def _build(self):
        top = ttk.Frame(self.root, padding=(8, 6))
        top.pack(fill='x')

        ttk.Label(top, text='串口:').pack(side='left')
        self.cmb = ttk.Combobox(top, textvariable=self.port_var, width=14,
                                state='readonly')
        self.cmb.pack(side='left', padx=4)
        ttk.Button(top, text='刷新', width=6,
                   command=self._refresh_ports).pack(side='left')
        ttk.Checkbutton(top, text='原始回显', variable=self.raw_echo).pack(
            side='left', padx=(6, 0))
        self.btn_conn = ttk.Button(top, text='连接', width=8,
                                   command=self._toggle_connect)
        self.btn_conn.pack(side='left', padx=6)
        ttk.Button(top, text='动画示教', width=10,
                   command=self._open_anim).pack(side='left')
        ttk.Button(top, text='3D 模型', width=8,
                   command=self._open_3d).pack(side='left', padx=(4, 0))
        ttk.Label(top, textvariable=self.info_var).pack(side='left', padx=10)

        body = ttk.Frame(self.root, padding=(8, 0))
        body.pack(fill='x')

        # ---- 机器人视图：滑块按【舵机的物理位置】摆，不按 J1~J5 依次排 ----
        jf = ttk.LabelFrame(
            body, text='机器人（滑块就在它该在的位置上：拖 = 下发目标角，点 = 选中去标定）',
            padding=2)
        jf.pack(fill='x', pady=4)
        self.cv = tk.Canvas(jf, width=CANVAS_W, height=CANVAS_H,
                            highlightthickness=0)
        self.cv.pack()
        self._draw_robot()
        self._build_joint_sliders()

        # ---- 数值 / 微调（按物理部位分组，方便照着从上往下调） ----
        tf = ttk.LabelFrame(body, text='数值 / 微调（目标角度 0~360.0°）', padding=4)
        tf.pack(fill='x', pady=2)
        for j in JOINT_ORDER:
            name = JOINT_INFO[j][0]
            f = ttk.Frame(tf)
            f.pack(fill='x', pady=1)

            btn = tk.Button(f, text='J%d' % j, width=3,
                            relief='sunken' if self.sel_var.get() == 'J%d' % j
                            else 'raised',
                            command=lambda j=j: self._select(j))
            btn.pack(side='left')

            ttk.Label(f, text=name, width=8).pack(side='left', padx=(4, 0))

            ent = ttk.Entry(f, width=7, font=MONO, justify='right')
            ent.pack(side='left', padx=(4, 0))
            ent.bind('<Return>', lambda e, j=j: self._on_entry(j))

            ttk.Button(f, text='-5', width=3,
                       command=lambda j=j: self._nudge(j, -5.0)).pack(side='left', padx=(3, 0))
            ttk.Button(f, text='+5', width=3,
                       command=lambda j=j: self._nudge(j, +5.0)).pack(side='left', padx=(1, 0))
            ttk.Button(f, text='下发', width=5,
                       command=lambda j=j: self._on_entry(j)).pack(side='left', padx=(3, 0))
            ttk.Button(f, text='松开', width=5,
                       command=lambda j=j: self._loose(j)).pack(side='left', padx=1)

            # ---- 运动范围（= 从机软限位 0xB0/0xC0）----
            # ★放在每一行而不是"标定区只对着选中关节"：调摆动范围时是 5 路轮着试的，
            #   逐个切换选中关节太慢。改完按回车或点[写限位]即下发并存入 NVS。
            ttk.Label(f, text='范围').pack(side='left', padx=(8, 2))
            v_lo = tk.StringVar(value='0.0')
            v_hi = tk.StringVar(value='360.0')
            e_lo = ttk.Entry(f, width=6, font=MONO, justify='right', textvariable=v_lo)
            e_lo.pack(side='left')
            e_lo.bind('<Return>', lambda e, j=j: self._apply_limits(j))
            ttk.Label(f, text='..').pack(side='left')
            e_hi = ttk.Entry(f, width=6, font=MONO, justify='right', textvariable=v_hi)
            e_hi.pack(side='left')
            e_hi.bind('<Return>', lambda e, j=j: self._apply_limits(j))
            ttk.Button(f, text='写限位', width=6,
                       command=lambda j=j: self._apply_limits(j)).pack(side='left', padx=(3, 0))
            self.lim_vars[j] = (v_lo, v_hi)

            # ---- 滑块反向：只改"拖动方向 ↔ 数值方向"的对应关系 ----
            # ★滑块的取值永远是真实角度（下发/回读/标定都不用换算），
            #   这里只是把行进方向掰过来：现场哪一路"往右拖反而往左转"就点一下。
            inv_btn = ttk.Button(f, width=6, command=lambda j=j: self._toggle_invert(j))
            inv_btn.pack(side='left', padx=(6, 0))
            inv_btn.configure(text='已反向' if self.invert.get(j) else '反向')

            lp = ttk.Label(f, text='P  ---.-', width=10, font=MONO)
            lp.pack(side='left', padx=(8, 0))
            la = ttk.Label(f, text='ADC ----', width=9, font=MONO)
            la.pack(side='left')
            ld = ttk.Label(f, text='DUTY ----', width=10, font=MONO)
            ld.pack(side='left')
            ls = ttk.Label(f, text='--', width=12)
            ls.pack(side='left')

            r = self.rows.setdefault(j, {})
            r.update({'btn': btn, 'entry': ent, 'p': lp, 'adc': la,
                      'duty': ld, 'st': ls, 'inv': inv_btn})

        # ---- 标定 / 限位 ----
        cf = ttk.LabelFrame(body, text='标定 / 限位（作用于选中的关节）', padding=6)
        cf.pack(fill='x', pady=4)

        r1 = ttk.Frame(cf)
        r1.pack(fill='x', pady=2)
        ttk.Label(r1, text='关节:').pack(side='left')
        ttk.Combobox(r1, textvariable=self.sel_var, width=4, state='readonly',
                     values=['J%d' % j for j in range(1, JOINTS + 1)]).pack(side='left', padx=4)
        ttk.Button(r1, text='读标定', width=8, command=self._read_cal).pack(side='left')
        ttk.Label(r1, text='   CAL_FLAGS:').pack(side='left')
        self.lbl_flags = ttk.Label(r1, text='-- (未读)', font=MONO)
        self.lbl_flags.pack(side='left', padx=4)
        ttk.Button(r1, text='读', width=4, command=self._read_flags).pack(side='left')

        r2 = ttk.Frame(cf)
        r2.pack(fill='x', pady=2)
        ttk.Label(r2, text='ADC 段:').pack(side='left')
        self.e_amin = ttk.Entry(r2, width=6, font=MONO, justify='right')
        self.e_amin.pack(side='left', padx=(4, 0))
        ttk.Label(r2, text='..').pack(side='left')
        self.e_amax = ttk.Entry(r2, width=6, font=MONO, justify='right')
        self.e_amax.pack(side='left', padx=(2, 0))
        ttk.Button(r2, text='用当前ADC填 amin', width=17,
                   command=lambda: self._fill_adc('amin')).pack(side='left', padx=6)
        ttk.Button(r2, text='填 amax', width=9,
                   command=lambda: self._fill_adc('amax')).pack(side='left')

        r3 = ttk.Frame(cf)
        r3.pack(fill='x', pady=2)
        ttk.Label(r3, text='角度段:').pack(side='left')
        self.e_dmin = ttk.Entry(r3, width=6, font=MONO, justify='right')
        self.e_dmin.pack(side='left', padx=(4, 0))
        ttk.Label(r3, text='..').pack(side='left')
        self.e_dmax = ttk.Entry(r3, width=6, font=MONO, justify='right')
        self.e_dmax.pack(side='left', padx=(2, 0))
        ttk.Label(r3, text='   （ADC 端点各自对应的角度，单位度）').pack(side='left')

        r4 = ttk.Frame(cf)
        r4.pack(fill='x', pady=2)
        ttk.Label(r4, text='软限位:').pack(side='left')
        self.e_lmin = ttk.Entry(r4, width=6, font=MONO, justify='right')
        self.e_lmin.pack(side='left', padx=(4, 0))
        ttk.Label(r4, text='..').pack(side='left')
        self.e_lmax = ttk.Entry(r4, width=6, font=MONO, justify='right')
        self.e_lmax.pack(side='left', padx=(2, 0))
        ttk.Button(r4, text='只写限位', width=10,
                   command=self._write_lim).pack(side='left', padx=8)
        ttk.Button(r4, text='整套写回', width=10,
                   command=self._write_cal).pack(side='left')
        ttk.Label(r4, text='   目标夹在软限位 ∩ 碳膜段安全区内（各内缩 2°）；标定自动存 NVS').pack(side='left')

        # ---- 辅助 ----
        af = ttk.LabelFrame(body, text='辅助', padding=6)
        af.pack(fill='x', pady=4)

        r5 = ttk.Frame(af)
        r5.pack(fill='x', pady=2)
        ttk.Button(r5, text='全部松开', width=10,
                   command=lambda: self._cmd('svo relax')).pack(side='left')
        ttk.Button(r5, text='清全部堵转', width=11,
                   command=lambda: self._cmd('svo clr all')).pack(side='left', padx=4)
        ttk.Button(r5, text='RESYNC', width=9,
                   command=lambda: self._cmd('svo resync')).pack(side='left')
        ttk.Button(r5, text='翻转方向', width=9,
                   command=self._flip_dir).pack(side='left', padx=4)
        ttk.Button(r5, text='J1~J4取反', width=9,
                   command=self._flip_all).pack(side='left', padx=4)
        ttk.Button(r5, text='CAL_RESET', width=11,
                   command=self._cal_reset).pack(side='left')

        r6 = ttk.Frame(af)
        r6.pack(fill='x', pady=2)
        ttk.Label(r6, text='开环测试 duty:').pack(side='left')
        self.e_duty = ttk.Entry(r6, width=6, font=MONO, justify='right')
        self.e_duty.insert(0, '800')
        self.e_duty.pack(side='left', padx=4)
        ttk.Button(r6, text='正转', width=6,
                   command=lambda: self._openloop(+1)).pack(side='left')
        ttk.Button(r6, text='反转', width=6,
                   command=lambda: self._openloop(-1)).pack(side='left', padx=3)
        ttk.Button(r6, text='停止', width=6,
                   command=lambda: self._cmd('svo olclear')).pack(side='left')
        ttk.Label(r6, text='（±%d，绕开闭环；用来验证电机与接线方向）'
                  % 2399).pack(side='left', padx=6)

        r7 = ttk.Frame(af)
        r7.pack(fill='x', pady=2)
        ttk.Label(r7, text='舵机 +5V（IO42 → U10 P-MOS，真正断电）:').pack(side='left')
        ttk.Checkbutton(r7, text='接通', variable=self.servo_pwr_var,
                        command=self._toggle_servo_pwr).pack(side='left', padx=4)
        ttk.Button(r7, text='读状态', width=7,
                   command=self._read_servo_pwr).pack(side='left')
        ttk.Label(r7, text='   svo pwr｜TPS61088 的 EN 关不干净时靠这路切断电机').pack(side='left')

        # ---- 初始态（Home）----
        r8 = ttk.LabelFrame(af, text='初始态（Home） · svo save / home / autohome',
                            padding=(6, 3))
        r8.pack(fill='x', pady=(4, 2))

        # 第 1 行：硬件里已保存的姿态 + 三个动作
        h1 = ttk.Frame(r8)
        h1.pack(fill='x', pady=1)
        ttk.Button(h1, text='刷新', width=6,
                   command=self._query_home).pack(side='left', padx=2)
        ttk.Button(h1, text='保存当前为初始态', width=16,
                   command=self._save_home).pack(side='left', padx=2)
        ttk.Button(h1, text='立即归位', width=9,
                   command=lambda: self._cmd('svo home', log=True)).pack(side='left', padx=2)
        self.home_state = tk.StringVar(value='硬件中：未读取')
        ttk.Label(h1, textvariable=self.home_state, foreground='#06c').pack(side='left', padx=10)

        # 第 2 行：空闲归位（界面临时值 → 应用 → 保存到设备）
        h2 = ttk.Frame(r8)
        h2.pack(fill='x', pady=1)
        ttk.Label(h2, text='空闲归位:').pack(side='left')
        self.home_sec = tk.StringVar(value='0')
        sp = ttk.Spinbox(h2, from_=0, to=3600, increment=10, width=6,
                         textvariable=self.home_sec)
        sp.pack(side='left', padx=2)
        sp.bind('<KeyRelease>', lambda e: self._refresh_ah_state())
        ttk.Label(h2, text='秒（0=关）').pack(side='left')
        ttk.Button(h2, text='应用（临时）', width=11,
                   command=self._apply_autohome).pack(side='left', padx=4)
        ttk.Button(h2, text='保存到设备', width=11,
                   command=self._save_autohome).pack(side='left')
        ttk.Button(h2, text='撤销', width=6,
                   command=self._discard_autohome).pack(side='left', padx=4)
        self.ah_state = tk.StringVar(value='')
        ttk.Label(h2, textvariable=self.ah_state, foreground='#c60').pack(side='left', padx=8)

        # ---- 日志 ----
        lf = ttk.LabelFrame(self.root, text='串口回显', padding=4)
        lf.pack(fill='both', expand=True, padx=8, pady=(0, 8))
        bar = ttk.Frame(lf)
        bar.pack(fill='x')
        ttk.Checkbutton(bar, text='记录状态轮询', variable=self.record_poll).pack(side='left')
        ttk.Button(bar, text='清空', width=6,
                   command=self._clear_log).pack(side='left', padx=6)
        self.txt = tk.Text(lf, height=8, wrap='none', font=MONO,
                           background='#101418', foreground='#d0d0d0')
        self.txt.pack(side='left', fill='both', expand=True)
        sb = ttk.Scrollbar(lf, orient='vertical', command=self.txt.yview)
        sb.pack(side='right', fill='y')
        self.txt.configure(yscrollcommand=sb.set)

    # ---------------- 机器人视图 ----------------
    def _torso_photo(self):
        """躯干贴图（tools/assets/robot_torso.png，实物渲染图裁出来的）。

        找不到 PIL 或图片时返回 None，界面自动退回几何矩形 ——
        只拷了脚本、没拷 assets 的场合也要能跑起来。
        """
        if getattr(self, '_torso_img', 0) != 0:
            return self._torso_img
        self._torso_img = None
        try:
            from PIL import Image, ImageTk
            p = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             'assets', 'robot_torso.png')
            if os.path.exists(p):
                self._torso_img = ImageTk.PhotoImage(Image.open(p))
        except Exception:
            self._torso_img = None
        return self._torso_img

    def _draw_robot(self):
        """画一个正视示意（头 / 躯干 / 双臂），滑块挂在对应部位旁边。

        ★为什么不用"J1~J5 五行"：编号是板子丝印，跟身体部位没对应关系。
          按位置画之后，"这个滑块是调哪儿的"一眼就能看出来。
        """
        c = self.cv
        cx = CANVAS_W // 2
        ink, pale, dark = '#4a6fa5', '#eaf1f8', '#2b4a6f'

        # 头（J3 的滑块挂在它正上方）
        c.create_oval(cx - 48, 68, cx + 48, 144, fill=pale, outline=ink, width=2)
        c.create_oval(cx - 24, 94, cx - 8, 110, fill=dark, outline='')
        c.create_oval(cx + 8, 94, cx + 24, 110, fill=dark, outline='')
        c.create_arc(cx - 22, 110, cx + 22, 136, start=200, extent=140,
                     style='arc', outline=dark, width=2)
        # 脖子 + 躯干（躯干优先贴实物渲染图，缺图时退回几何矩形）
        c.create_rectangle(cx - 10, 144, cx + 10, 158, fill='#cfdcea', outline='')
        photo = self._torso_photo()
        c.create_rectangle(cx - 58, 158, cx + 58, 276, fill=pale, outline='')
        if photo is not None:
            c.create_image(cx, 217, image=photo)
        c.create_rectangle(cx - 58, 158, cx + 58, 276, fill='', outline=ink, width=2)
        if photo is None:
            c.create_text(cx, 210, text='躯干', fill='#8a9bb0', font=('', 8))
        # 双臂
        c.create_line(cx - 58, 182, cx - 112, 254, fill=ink, width=14, capstyle='round')
        c.create_line(cx + 58, 182, cx + 112, 254, fill=ink, width=14, capstyle='round')

    def _mk_scale(self, j, kind, x, y, length, invert=None):
        """在画布上放一个关节滑块（kind: 'h' 横向 / 'v' 纵向）。

        方向约定（与实测一致）：0 在左(下)、360 在右(上)。
          · 横向 = 开合/左右转：往左张、往右合；头部往左/往右转
          · 纵向 = 抬落臂：往上 360（抬臂）、往下 0（落臂）
        ★invert=True 把区间接反（from_=360, to=0），于是往上拖得到 0、往下拖得到 360。
          好处是滑块的【取值仍然是真实角度】，下发/回读/标定都不用换算，
          只在显示层把行进方向掰正，不会引入第二套坐标系。
        ★invert=None 时取 self.invert[j]：每行有一个[反向]按钮，现场随时可切，
          并写进 servo_tuner_prefs.json，下次启动保持。
        """
        # 区间取该关节的【运动范围】（读到标定后由 _apply_slider_range 更新）：
        # 滑块两端就是允许的最小/最大角，拖到头也不会把目标送出范围。
        if invert is None:
            invert = self.invert.get(j, j in INVERTED_JOINTS)
        lo, hi = self.limits[j]
        start, end = (hi, lo) if invert else (lo, hi)
        sc = ttk.Scale(self.cv,
                       from_=start, to=end,
                       orient=('horizontal' if kind == 'h' else 'vertical'),
                       length=length,
                       command=lambda v, j=j: self._on_scale(j, v))
        sc.bind('<ButtonPress-1>', lambda e, j=j: self._begin_drag(j))
        sc.bind('<ButtonRelease-1>', lambda e, j=j: self._on_scale_release(j))

        self.cv.create_window(x, y, window=sc, anchor='nw',
                              width=(length if kind == 'h' else 18),
                              height=(18 if kind == 'h' else length))

        name = JOINT_INFO[j][0]
        if kind == 'h':
            lx, ly, vx, vy = x + length // 2, y - 5, x + length // 2, y + 22
        else:
            lx, ly, vx, vy = x + 9, y - 5, x + 9, y + length + 4

        self.cv.create_text(lx, ly, anchor='s', text='J%d %s' % (j, name),
                            fill='#2b4a6f', font=('Microsoft YaHei UI', 9, 'bold'))
        vid = self.cv.create_text(vx, vy, anchor='n', text='P  ---.-',
                                  fill='#5b7fa6', font=('Consolas', 9))

        # 纵向滑块把"哪头是抬、哪头是落"直接标在下面：这两路的数值方向相反，
        # 光看滑块看不出来，标错一次就得重新标定
        if kind == 'v':
            up, down = (lo, hi) if invert else (hi, lo)
            self.cv.create_text(vx, vy + 17, anchor='n',
                                text='↑抬=%.0f · ↓落=%.0f' % (up, down),
                                fill='#9aa8b8', font=('', 8))

        r = self.rows.setdefault(j, {})
        r.update({'scale': sc, 'cv_val': vid})

        self.slider_geom[j] = (kind, x, y, length, invert)
        self._draw_limit_labels(j)

    def _build_joint_sliders(self):
        """滑块摆位（坐标是画布绝对坐标，改这里就能挪位置）。

        左臂那一组（J5 开合 / J2 旋转）在屏幕左，右臂（J1 / J4）在屏幕右；
        想换边只改 ARM_LEFT_ON_SCREEN_LEFT。
        """
        cx = CANVAS_W // 2
        left, right = (5, 2), (1, 4)          # (开合, 旋转)
        if not ARM_LEFT_ON_SCREEN_LEFT:
            left, right = right, left

        # 头：横着拖 = 头左右转
        self._mk_scale(3, 'h', cx - 95, 30, 190)

        for joints, h_x, v_x in ((left, cx - 250, cx - 282),
                                 (right, cx + 130, cx + 282)):
            j_open, j_rot = joints
            self._mk_scale(j_open, 'h', h_x, 190, 120)     # 开合：左右拖
            # 旋转：上下拖；方向由 self.invert[j] 决定（每行[反向]按钮可切）
            self._mk_scale(j_rot, 'v', v_x, 140, 118)

    def _draw_limit_labels(self, j):
        """在滑块两端标出当前运动范围。

        ★这两个数字就是下发到从机 0xB0/0xC0 的软限位：改完范围立刻重画，
          拖滑块时一眼就能看出"到头了没有"。
        """
        g = self.slider_geom.get(j)
        if not g:
            return
        kind, x, y, length, invert = g
        lo, hi = self.limits[j]
        start_v, end_v = (hi, lo) if invert else (lo, hi)

        for old in self.lim_txt.pop(j, ()):
            self.cv.delete(old)

        style = {'fill': '#8a5a00', 'font': ('Consolas', 8, 'bold')}
        if kind == 'h':
            a = self.cv.create_text(x, y + 20, anchor='nw', text='%.0f' % start_v, **style)
            b = self.cv.create_text(x + length, y + 20, anchor='ne',
                                    text='%.0f' % end_v, **style)
        else:
            a = self.cv.create_text(x - 4, y + length, anchor='se',
                                    text='%.0f' % start_v, **style)
            b = self.cv.create_text(x - 4, y, anchor='ne', text='%.0f' % end_v, **style)
        self.lim_txt[j] = (a, b)

    def _apply_slider_range(self, j):
        """把滑块的可拖区间改成该关节的运动范围（保持当前值不越界）。"""
        sc = self.rows.get(j, {}).get('scale')
        g = self.slider_geom.get(j)
        if sc is None or g is None:
            return
        _, _, _, _, invert = g
        lo, hi = self.limits[j]
        start, end = (hi, lo) if invert else (lo, hi)
        cur = clamp_range(sc.get(), lo, hi)
        sc.configure(from_=start, to=end)
        try:
            sc.set(cur)
        except Exception:
            pass

    def _begin_drag(self, j):
        """按下滑块：进入拖动 + 顺手把这一路选成标定对象"""
        self.drag[j] = True
        if self.sel_var.get() != 'J%d' % j:
            self._select(j)

    def _toggle_invert(self, j):
        """翻转 J 的滑块方向（只影响拖动方向，不改任何下发的角度值）。

        为什么单独给每路一个开关：同一个机器人上，"往右拖"对 J1 可能是合拢、
        对 J2 却是张开；这跟电机极性（DIR_MASK）是两件事 ——
        DIR_MASK 决定【转哪边】，这里只决定【手柄往哪推】。
        所以两者互不影响：方向反了先确认 DIR_MASK，手感别扭才用这个。
        """
        g = self.slider_geom.get(j)
        if not g:
            return
        kind, x, y, length, invert = g
        invert = not invert
        self.slider_geom[j] = (kind, x, y, length, invert)
        self.invert[j] = invert

        self._apply_slider_range(j)      # 重设 from_/to_，当前值夹回新区间
        self._draw_limit_labels(j)       # 两端刻度跟着换边
        save_prefs(self.invert)          # 下次启动保持

        r = self.rows.get(j) or {}
        if r.get('inv') is not None:
            r['inv'].configure(text='已反向' if invert else '反向')

        self._log(['-- J%d 滑块方向：%s（只是拖动方向，下发/回读的角度值没变）'
                   % (j, '已反向' if invert else '已恢复正向')])

    # ---------------- 串口 ----------------
    def _refresh_ports(self):
        if list_ports is None:
            return
        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        self.cmb['values'] = [p.device for p in ports]
        if ports and not self.port_var.get():
            # 默认别落在蓝牙虚拟口上（本机有 8 个，排在真串口前面）
            self.port_var.set(pick_port() or ports[0].device)

    def _toggle_connect(self):
        if self.link.is_open:
            self.link.close()
            self.btn_conn.configure(text='连接')
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning(APP_TITLE, '请选择串口')
            return
        try:
            self.link.open(port)
        except Exception as exc:
            self._refresh_ports()          # 端口号可能变了（换过 USB 口/重插过），顺手刷一下
            txt = str(exc)
            busy = ('PermissionError' in txt or '拒绝访问' in txt
                    or 'Access is denied' in txt or 'could not open port' in txt)
            if busy:
                why = ('串口是【独占】的：同一时刻只能有一个程序打开它。按可能性排序 ——\n'
                       '  1) 已经开着一个「总线舵机调试台」窗口（最常见）\n'
                       '  2) idf.py monitor / 烧写工具 / 串口助手 / 串口调试器 还开着\n'
                       '  3) 换过 USB 口或重插过板子 → 端口号变了，点[刷新]看新号\n'
                       '  4) 板子还在下载模式（刚烧完），拔插一次 USB 再试')
            else:
                why = '端口可能不存在或已掉线，点[刷新]看看列表还在不在。'
            messagebox.showerror(APP_TITLE, '打开 %s 失败：\n%s\n\n%s' % (port, exc, why))
            for line in why.split('\n'):
                self._log(['!! %s' % line.strip()])
            return
        self.btn_conn.configure(text='断开')
        self.bad_polls = 0
        self._log(['== 已连接 %s @ %d ==' % (port, BAUD)])
        self._cmd('svo st')
        self._read_all_cals()           # 5 路运动范围一次读齐（滑块两端才有真实刻度）
        self._read_servo_pwr()          # 顺手把舵机 5V 的实际状态读回来对齐开关

    def _on_link_state(self, opened, port):
        if not opened:
            self.info_var.set('未连接')

    # ---------------- 3D 模型查看 ----------------
    def _open_3d(self):
        """打开 3D 查看器（浏览器）。

        ★为什么不画在 Tkinter 里：STEP 是 B-rep 实体，得靠 OpenCASCADE 解析；
          画布也吃不住几万个三角面。浏览器端用 three.js + occt-import-js（WASM 版
          OpenCASCADE）就能做到"上传 STEP、拖着转、滚轮缩放"，本机不用装任何大库。
        """
        py = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'view3d.py')
        if not os.path.exists(py):
            messagebox.showwarning(APP_TITLE, '找不到 view3d.py（3D 查看器模块）')
            return
        try:
            subprocess.Popen([sys.executable, py],
                             cwd=os.path.dirname(py),
                             creationflags=getattr(subprocess, 'CREATE_NEW_CONSOLE', 0))
        except Exception as e:
            messagebox.showerror(APP_TITLE, '启动 3D 查看器失败：%s' % e)

    # ---------------- 动画示教窗口 ----------------
    def _open_anim(self):
        w = getattr(self, '_anim_win', None)
        if w is not None and w.win.winfo_exists():
            w.win.deiconify()
            w.win.lift()
            return
        self._anim_win = AnimWindow(self)

    # ---------------- 命令 ----------------
    def _cmd(self, cmd, tag=None, callback=None, log=True):
        if not self.link.is_open:
            self._log(['!! 未连接串口'])
            return
        cb = self._wrap_cb(callback, log)
        self.link.submit(cmd, tag=tag, callback=cb)

    def _wrap_cb(self, callback, log):
        def inner(lines):
            if log or callback:
                def ui():
                    # 勾了「原始回显」就把用户主动发的那些命令的原始回复倒出来。
                    # 轮询（log=False）不走这里，所以不会刷屏。
                    if log and self.raw_echo.get():
                        self._log(['< %s' % ln for ln in lines]
                                  or ['< （这一条没有任何回显）'])
                    if callback:
                        callback(lines)
                self.root.after(0, ui)
        return inner

    def _selected(self):
        try:
            return int(self.sel_var.get().lstrip('Jj'))
        except ValueError:
            return 1

    def _select(self, j):
        self.sel_var.set('J%d' % j)
        for k, r in self.rows.items():
            r['btn'].configure(relief='sunken' if k == j else 'raised')
        self._read_cal()

    # ---------------- 角度 ----------------
    def _set_angle(self, j, deg, log=False):
        # ★先夹进该关节的运动范围：滑块到头、手输越界、微调超限，全都在这里统一兜住，
        #   不会出现"界面显示 350°、从机被夹到 335°"这种两套坐标系的错觉。
        lo, hi = self.limits[j]
        want = float(deg)
        deg = clamp_range(want, lo, hi)
        if abs(deg - want) > 0.05:
            self._log(['!! J%d 目标 %.1f° 超出运动范围 %.1f..%.1f° → 已夹到 %.1f°'
                       % (j, want, lo, hi, deg)])
        if not self.link.is_open:
            self._log(['!! 未连接串口'])
            return
        if log:
            # 回车确认 / 松手：走队列，要看到回显（失败能看到原因）
            self.link.submit(
                'svo t %d %.1f' % (j, deg), tag='t%d' % j,
                callback=lambda lines: self.root.after(
                    0, lambda: self._log(lines[:3])))
        else:
            # ★拖动过程：直写串口，不进队列、不等回显。
            #   拖动是覆盖式命令，丢一条无所谓，但绝不能排在 svo st 后面 ——
            #   一条 svo st 要跑 8 个 I2C 事务 + 十几行输出（2026-10-21 现场
            #   就是因为排在它后面，拖一下滑块电机过半秒才动）。
            self.link.send_raw('svo t %d %.1f' % (j, deg))

    def _on_scale(self, j, val):
        try:
            deg = float(val)
        except ValueError:
            return
        ent = self.rows[j]['entry']
        ent.delete(0, 'end')
        ent.insert(0, '%.1f' % deg)
        if not self.drag.get(j):
            return                        # 程序化 set() 也会触发本回调 → 忽略
        now = time.time()
        if now - self.last_send[j] < SEND_THROTTLE:
            return
        self.last_send[j] = now
        self._set_angle(j, deg)

    def _on_scale_release(self, j):
        self.drag[j] = False
        try:
            deg = float(self.rows[j]['entry'].get())
        except ValueError:
            return
        self._set_angle(j, deg, log=True)

    def _on_entry(self, j):
        try:
            deg = float(self.rows[j]['entry'].get())
        except ValueError:
            self._log(['!! J%d 角度不合法' % j])
            return
        lo, hi = self.limits[j]
        deg = clamp_range(deg, lo, hi)
        self._set_angle(j, deg, log=True)

    def _nudge(self, j, delta):
        try:
            deg = float(self.rows[j]['entry'].get())
        except ValueError:
            deg = 0.0
        lo, hi = self.limits[j]
        deg = clamp_range(deg + delta, lo, hi)
        self.rows[j]['entry'].delete(0, 'end')
        self.rows[j]['entry'].insert(0, '%.1f' % deg)
        self._set_angle(j, deg, log=True)

    def _loose(self, j):
        """把该关节目标设成当前位置 → 误差 0 → 从机输出 0"""
        st = self.state.get(j)
        if not st:
            self._log(['!! J%d 还没有状态回读' % j])
            return
        self.rows[j]['entry'].delete(0, 'end')
        self.rows[j]['entry'].insert(0, '%.1f' % st['p'])
        self._set_angle(j, st['p'], log=True)

    # ---------------- 标定 / 限位 ----------------
    def _read_cal(self):
        j = self._selected()
        self._cmd('svo cal %d' % j, tag='cal%d' % j,
                  callback=lambda lines: self._apply_cal(j, lines), log=True)

    def _read_all_cals(self):
        """连上就把 5 路标定读一遍 —— 只为拿到每路的 [lim_min, lim_max]。

        ★好处：5 个滑块的两端标注和可拖区间立刻是真实值，不用"逐个选中 → 读标定"
          才知道这一路能走到哪；填的范围也不会因为没读过而按 0~360 瞎下发。
        """
        for j in range(1, JOINTS + 1):
            self._cmd('svo cal %d' % j, tag='cal%d' % j, log=False,
                      callback=lambda lines, j=j: self._apply_cal(
                          j, lines, fill_entries=False))

    def _apply_cal(self, j, lines, fill_entries=True):
        cal = parse_cal(lines)
        if not cal:
            self._log_raw(lines, 'J%d 标定解析失败' % j)
            return
        self.cal_cache[j] = cal

        # 把该路的 [lim_min, lim_max] 同步到滑块区间和那一行的两个输入框
        self._set_local_limits(j, cal['lim_min'], cal['lim_max'])

        if not fill_entries:
            # 连上串口时批量读 5 路：只用来填范围，不去动标定区那几格
            return

        for ent, key in ((self.e_amin, 'adc_min'), (self.e_amax, 'adc_max'),
                         (self.e_dmin, 'deg_min'), (self.e_dmax, 'deg_max'),
                         (self.e_lmin, 'lim_min'), (self.e_lmax, 'lim_max')):
            ent.delete(0, 'end')
            if key.startswith('adc'):
                ent.insert(0, '%d' % cal[key])
            else:
                ent.insert(0, '%.1f' % cal[key])

    def _set_local_limits(self, j, lo, hi):
        """本地记下运动范围并同步显示（不发串口）。

        同步三处：滑块可拖区间、滑块两端标注、该关节那一行的两个输入框；
        若该路正好是标定区选中的关节，标定区的"软限位"两格也跟着走。
        """
        lo, hi = float(lo), float(hi)
        if lo > hi:
            lo, hi = hi, lo
        self.limits[j] = [lo, hi]

        v_lo, v_hi = self.lim_vars[j]
        v_lo.set('%.1f' % lo)
        v_hi.set('%.1f' % hi)

        self._apply_slider_range(j)
        self._draw_limit_labels(j)

        if j == self._selected():
            for ent, val in ((self.e_lmin, lo), (self.e_lmax, hi)):
                ent.delete(0, 'end')
                ent.insert(0, '%.1f' % val)

    def _apply_limits(self, j):
        """把该关节输入框里的 [下限, 上限] 写进从机（软限位 0xB0/0xC0）。

        ★只动软限位，ADC 段与角度段保持不变。
          ESP32 侧 `svo cal` 成功后会立刻存 NVS（v1.6），所以从机复位 / 重连 /
          换电池之后都会自动把这个范围重新下发 —— 标一次就够。
        """
        v_lo, v_hi = self.lim_vars[j]
        try:
            lo = float(v_lo.get())
            hi = float(v_hi.get())
        except ValueError:
            messagebox.showwarning(APP_TITLE, 'J%d 运动范围不是合法数字' % j)
            return

        lo = max(0.0, min(360.0, lo))
        hi = max(0.0, min(360.0, hi))
        if lo >= hi:
            messagebox.showwarning(
                APP_TITLE, 'J%d 下限必须小于上限（当前 %.1f..%.1f）' % (j, lo, hi))
            return

        cal = self.cal_cache.get(j)
        if cal is None:
            # 还没读过这一路 → 先读再写，避免拿别人的 ADC 段覆盖它
            self._cmd('svo cal %d' % j, tag='calr%d' % j, log=False,
                      callback=lambda lines: self._apply_limits_with(j, lines, lo, hi))
            return
        self._write_limits(j, cal, lo, hi)

    def _apply_limits_with(self, j, lines, lo, hi):
        cal = parse_cal(lines)
        if not cal:
            self._log_raw(lines, 'J%d 标定读不到，无法写运动范围' % j)
            return
        self.cal_cache[j] = cal
        self._write_limits(j, cal, lo, hi)

    def _write_limits(self, j, cal, lo, hi):
        self._cmd('svo cal %d %d %d %.1f %.1f %.1f %.1f'
                  % (j, cal['adc_min'], cal['adc_max'],
                     cal['deg_min'], cal['deg_max'], lo, hi),
                  tag='limw%d' % j, log=True)
        self._set_local_limits(j, lo, hi)
        self._log(['-- J%d 运动范围 → %.1f..%.1f°（已下发；ESP32 同时存 NVS）'
                   % (j, lo, hi)])

    def _fill_adc(self, which):
        j = self._selected()
        st = self.state.get(j)
        if not st:
            self._log(['!! J%d 还没有 ADC 回读' % j])
            return
        ent = self.e_amin if which == 'amin' else self.e_amax
        ent.delete(0, 'end')
        ent.insert(0, '%d' % st['adc'])
        self._log(['-- 已把 J%d 当前 ADC=%d 填入 %s' % (j, st['adc'], which)])

    def _read_flags(self):
        self._cmd('svo calflags', tag='cf',
                  callback=lambda lines: self._apply_flags(lines), log=True)

    def _apply_flags(self, lines):
        v = parse_calflags(lines)
        self.lbl_flags.configure(text='-- (未读到)' if v is None else
                                 ('0x%02X  %s' % (v, ''.join(
                                     'J%d:%d ' % (j, (v >> (j - 1)) & 1)
                                     for j in range(1, JOINTS + 1)))))

    def _gather(self):
        """从输入框收集 6 个值；失败返回 None"""
        try:
            amin = int(float(self.e_amin.get()))
            amax = int(float(self.e_amax.get()))
            dmin = float(self.e_dmin.get())
            dmax = float(self.e_dmax.get())
            lmin = float(self.e_lmin.get())
            lmax = float(self.e_lmax.get())
        except ValueError:
            messagebox.showwarning(APP_TITLE, '标定框里有不合法的数字')
            return None
        if not (0 <= amin <= 4095 and 0 <= amax <= 4095):
            messagebox.showwarning(APP_TITLE, 'ADC 端点必须在 0..4095')
            return None
        return amin, amax, dmin, dmax, lmin, lmax

    def _write_cal(self):
        j = self._selected()
        vals = self._gather()
        if not vals:
            return
        amin, amax, dmin, dmax, lmin, lmax = vals
        self._log(['-- 写 J%d 标定：ADC %d..%d → %.1f..%.1f°，软限位 %.1f..%.1f°'
                   % (j, amin, amax, dmin, dmax, lmin, lmax)])
        self._cmd('svo cal %d %d %d %.1f %.1f %.1f %.1f'
                  % (j, amin, amax, dmin, dmax, lmin, lmax),
                  tag='calw%d' % j, log=True)

    def _write_lim(self):
        """只改软限位：用缓存的 ADC/角度段 + 框里的限位"""
        j = self._selected()
        cal = self.cal_cache.get(j)
        if not cal:
            messagebox.showinfo(APP_TITLE, '请先点“读标定”拿到 J%d 的 ADC/角度段' % j)
            return
        try:
            lmin = float(self.e_lmin.get())
            lmax = float(self.e_lmax.get())
        except ValueError:
            messagebox.showwarning(APP_TITLE, '软限位不是合法数字')
            return
        if lmin > lmax:
            messagebox.showwarning(APP_TITLE, '软限位下限必须 ≤ 上限')
            return
        self._log(['-- 只改 J%d 软限位 → %.1f..%.1f°（ADC 段 %d..%d 保持不变）'
                   % (j, lmin, lmax, cal['adc_min'], cal['adc_max'])])
        self._write_limits(j, cal, lmin, lmax)

    # ---------------- 辅助动作 ----------------
    def _flip_dir(self):
        j = self._selected()
        self._cmd('svo dir %d flip' % j, tag='dir', log=True)

    def _flip_all(self):
        """J1~J4 一起取反：先读 DIR_MASK，再按位或上 FLIP_MASK_J14 写回。

        ★为什么需要它：实测 J1~J4 的电机极性相对电位器是反的 —— 表现为
          "T 调大、P 反而变小/跑飞"，因为闭环成了正反馈。这四路的 DIR_MASK
          位应当是 1，写下去立刻见效。
        ★会自动保存：ESP32 在 `svo dir` 写成功后会立刻把 mask 存进 NVS，
          每次上线（开机/重连/硬复位/开 5V）自动补发，重启不用再翻。
          （从机自己只认编译期的 SERVO_MOTOR_DIR_MASK，它的 RAM 复位就丢。）
        ★读-改-写是为了保住 J5（bit4）的现有状态，不把它一起翻掉。
        """
        self._cmd('svo dir', tag='dirr', callback=self._apply_flip_all)

    def _apply_flip_all(self, lines):
        cur = parse_dirmask(lines)
        if cur is None:
            self._log(['-- 读 DIR_MASK 失败，直接写 0x%02X' % FLIP_MASK_J14])
            self._cmd('svo dir 0x%02X' % FLIP_MASK_J14, tag='dirw')
            return
        new = cur | FLIP_MASK_J14
        if new == cur:
            self._log(['-- DIR_MASK 已是 0x%02X，J1~J4 无需改动' % cur])
            return
        self._log(['-- 写 DIR_MASK 0x%02X → 0x%02X （J1~J4 取反，J5 保持不变）'
                   % (cur, new)])
        self._cmd('svo dir 0x%02X' % new, tag='dirw')

    def _cal_reset(self):
        if not messagebox.askyesno(APP_TITLE,
                                   'CAL_RESET 会恢复出厂默认标定并清掉 CAL_FLAGS：\n'
                                   '未重新标定并置位的关节将判为位置未知、输出恒 0。\n'
                                   '继续？'):
            return
        self._cmd('svo calreset', tag='cr', log=True)

    def _openloop(self, sign):
        j = self._selected()
        try:
            duty = abs(int(float(self.e_duty.get())))
        except ValueError:
            messagebox.showwarning(APP_TITLE, 'duty 不是合法数字')
            return
        duty = min(duty, 2399)
        self._cmd('svo ol %d %d' % (j, sign * duty), tag='ol', log=True)

    # ---------------- 舵机 +5V 通断 ----------------
    def _toggle_servo_pwr(self):
        """切 IO42（U10 P-MOS）→ +5V_SERVO 真正通/断。

        ★存在的理由：TPS61088 的 EN 拉低后输出端仍有残压，仅靠 IO40 关不掉电机，
          会出现"有电无指令"的误触发。这路 P-MOS 才是真正把电机断电的开关。
        ★PY32 从机由常开 +3V3 供电，所以断开舵机 5V 后 I2C 通信与位置回读不受影响。
        """
        on = bool(self.servo_pwr_var.get())
        self._log(['-- 舵机 +5V → %s（svo pwr %d）' % ('接通' if on else '断开', 1 if on else 0)])
        self._cmd('svo pwr %d' % (1 if on else 0), tag='pwr')

    def _read_servo_pwr(self):
        self._cmd('svo pwr', tag='pwrr', callback=self._apply_servo_pwr)

    def _apply_servo_pwr(self, lines):
        v = parse_servo_pwr(lines)
        if v is None:
            self._log_raw(lines, '舵机 5V 状态解析失败')
            return
        self.servo_pwr_var.set(v)       # Checkbutton 的 command 只在用户点击时触发，不会回环
        self._log(['-- 舵机 +5V 当前：%s' % ('接通' if v else '断开')])

    # ---------------- 初始态（Home） ----------------
    def _query_home(self):
        """读硬件里已保存的初始态 + 当前空闲归位设置。"""
        if not self.link.is_open:
            return
        self.link.submit('svo pose', tag='pose',
                         callback=lambda lines: self.root.after(
                             0, lambda: self._on_pose(lines)))
        self.link.submit('svo autohome', tag='ah',
                         callback=lambda lines: self.root.after(
                             0, lambda: self._on_autohome(lines)))

    def _on_pose(self, lines):
        d = {}
        for ln in lines:
            m = RE_POSE_ITEM.search(ln)
            if m:
                d[int(m.group(1))] = float(m.group(2))
        if d:
            self.home_state.set('硬件中：' + '  '.join(
                'J%d=%.1f' % (j, d[j]) for j in sorted(d)))
            return
        for ln in lines:
            if RE_NO_HOME.search(ln):
                self.home_state.set('硬件中：还没保存过（点左侧「保存当前为初始态」）')
                return

    def _on_autohome(self, lines):
        cur = saved = None
        for ln in lines:
            m = RE_AUTOHOME.search(ln)
            if not m:
                continue
            cur = int(m.group(1))
            u = RE_AH_UNSAVED.search(ln)
            saved = int(u.group(1)) if u else cur
        if cur is None:
            return
        self.ah_dev, self.ah_saved = cur, saved
        if not self._ah_inited:
            # 首次回读：输入框同步成设备值，否则一上来就显示"界面 0 待应用"
            self.home_sec.set(str(cur))
            self._ah_inited = True
        self._refresh_ah_state()

    def _refresh_ah_state(self):
        """把"设备生效 / 已存 NVS / 界面待应用"三种状态说清楚。"""
        if self.ah_dev is None:
            return
        parts = []
        if self.ah_dev != self.ah_saved:
            parts.append('设备生效 %ds / 已存 %ds ★未保存'
                         % (self.ah_dev, self.ah_saved))
        else:
            parts.append('设备已存 %ds（重启不丢）' % self.ah_saved)
        try:
            want = int(float(self.home_sec.get()))
        except ValueError:
            want = None
        if want is not None and want != self.ah_dev:
            parts.append('界面 %ds 待应用' % want)
        self.ah_state.set('  ·  '.join(parts))

    def _save_home(self):
        if messagebox.askyesno(
                APP_TITLE,
                '把 5 路【当前实际位置】存为初始态？\n\n'
                '会立刻写进设备 NVS，重启不丢。\n'
                '要求 5 路位置都可信（有任一路 POS_VALID=否 会被设备拒绝）。'):
            self._cmd('svo save', log=True)
            self.root.after(700, self._query_home)

    def _apply_autohome(self):
        try:
            sec = int(float(self.home_sec.get()))
        except ValueError:
            messagebox.showwarning(APP_TITLE, '请输入 0~3600 的整数秒')
            return
        sec = max(0, min(3600, sec))
        self.home_sec.set(str(sec))
        # ★临时生效：设备只改运行时，不写 Flash
        self._log(['-- 空闲归位 → %d 秒（临时生效，还没有保存到设备）' % sec])
        self._cmd('svo autohome %d' % sec, log=True)
        self.root.after(700, self._query_home)

    def _save_autohome(self):
        # 先把界面值应用过去，再落盘 —— 免得用户改了数值直接点保存却存了旧值
        try:
            sec = max(0, min(3600, int(float(self.home_sec.get()))))
        except ValueError:
            sec = None
        if sec is not None and sec != self.ah_dev:
            self._cmd('svo autohome %d' % sec, log=True)
        self._log(['-- 保存空闲归位到设备（写 NVS）'])
        self._cmd('svo autohome save', log=True)
        self.root.after(800, self._query_home)

    def _discard_autohome(self):
        """丢弃临时改动，从设备的 NVS 重新读回。"""
        self._cmd('svo autohome load', log=True)
        self.root.after(700, self._query_home)

    # ---------------- 轮询与刷新 ----------------
    def _poll(self):
        # ★拖动期间暂停轮询。拖动走 send_raw 直写，若同时有 svo st 在等哨兵，
        #   两边的哨兵会互相污染（st 提前收工 → 解析失败），而且轮询本身也占串口。
        #   松手后 _on_scale_release 走队列，下一次 _poll 自然恢复。
        if self.link.is_open and not any(self.drag.values()):
            self.link.submit('svo st', tag='st',
                             callback=lambda lines: self.root.after(
                                 0, lambda: self._apply_status(lines)))
            # 初始态 / 空闲归位：连上先查一次，之后约 1.8 秒回读一次
            # （不每轮查是为了别占串口带宽，这两项数值很少变）
            self._slow += 1
            if self.ah_dev is None or self._slow % 6 == 0:
                self._query_home()
        self.root.after(POLL_MS, self._poll)

    def _apply_status(self, lines):
        if self.record_poll.get():
            self._log(lines)
        st = parse_status(lines)
        if not st:
            # 板子没回话（或回话不成形）。只在第 1 次和每 40 次报一回，别刷屏。
            self.bad_polls += 1
            if self.bad_polls == 1 or self.bad_polls % 40 == 0:
                self._log_raw(lines, '状态回显解析失败（第 %d 次轮询）' % self.bad_polls)
            return
        self.last_st = st          # ★动画示例的基准姿态
        if self.bad_polls:
            self._log(['-- 状态回显恢复正常（之前失败 %d 次）' % self.bad_polls])
            self.bad_polls = 0
        if st['online'] is False:
            self.info_var.set('从机离线（STATUS 里没报 INITED）')
        else:
            ver = st['version']
            extra = ''
            if ver is not None and ver != EXPECT_FW:
                extra = ('  **版本不符：界面按 0x%02X 校验（从机 0x%02X）**'
                         % (EXPECT_FW, ver))
            elif st['status'] is not None:
                if st['status'] & STATUS_POS_UNKNOWN:
                    extra = '  有路位置未知'
                if not (st['status'] & STATUS_INITED):
                    extra = '  **未 INITED**'
            self.info_var.set('从机在线  VERSION=%s  STATUS=%s  DIR_MASK=%s%s'
                              % ('0x%02X' % ver if ver is not None else '--',
                                 '0x%02X' % st['status'] if st['status'] is not None else '--',
                                 '0x%02X' % st['dir_mask'] if st['dir_mask'] is not None else '--',
                                 extra))

        for j, d in st['joints'].items():
            self.state[j] = d
            r = self.rows[j]
            r['p'].configure(text='P  %6.1f' % d['p'])
            vid = r.get('cv_val')
            if vid is not None:          # 画布上的实时角度（就在滑块旁边，边拖边看）
                self.cv.itemconfigure(vid, text='P %5.1f°' % d['p'])
            r['adc'].configure(text='ADC %4d' % d['adc'])
            r['duty'].configure(text='DUTY %5d' % d['duty'])
            if d['stalled']:
                r['st'].configure(text='堵转', foreground='#c02020')
            elif not d['pos_valid']:
                r['st'].configure(text='位置未知', foreground='#c07000')
            else:
                r['st'].configure(text='正常', foreground='#108010')
            if not self.drag.get(j):      # 用户没在拖 → 用下发的目标同步滑块
                r['scale'].set(d['t'])

    # ---------------- 日志 ----------------
    def _log(self, lines):
        if not lines:
            return
        for ln in lines:
            self.txt.insert('end', ln + '\n')
        total = int(self.txt.index('end-1c').split('.')[0])
        if total > MAX_LOG_LINES:
            self.txt.delete('1.0', '%d.0' % (total - MAX_LOG_LINES + 1))
        self.txt.see('end')

    def _log_raw(self, lines, why):
        """解析失败时把原始回显倒出来 —— 否则"解析失败"根本没法定位。"""
        self._log(['!! %s（收到 %d 行）' % (why, len(lines))])
        if not lines:
            self._log(['< （一个字节都没收到：板子没回话，跟解析无关）'])
            return
        for ln in lines[:15]:
            self._log(['< %s' % ln])
        if len(lines) > 15:
            self._log(['< ...（还有 %d 行）' % (len(lines) - 15)])

    def _clear_log(self):
        self.txt.delete('1.0', 'end')

    def _on_close(self):
        self.link.close()
        self.root.destroy()


# ============================================================================
# 自测 / 入口
# ============================================================================

SAMPLE_ST = [
    'I (12345) servo: 电位器 ADC(J1..J5) = 1823 1900 500 2200 1600   POS_VALID=0x1F',
    '从机：在线   VERSION=0x18   STATUS=0x91   FAULT=0x00   DIR_MASK=0x04',
    '      STATUS: INITED 5V_SENSE=1  **有位置未知的关节（看 POS_VALID 列）**',
    '  J    T(deg)   P(deg)      ADC   POS_VALID  stall   duty',
    '  J1  175.1    174.8    1823        是       否    120',
    '  J2    0.0      0.0       0      **否**       否    0 (未输出)',
    '  J3   30.5     30.5     2199        是     **是**   -1500',
    '        （T/P 单位 0.1°，单圈绝对角 0~360.0°；POS_VALID=否 → 从机判该路位置未知、已切断该路输出）',
]

SAMPLE_CAL = [
    'J5 标定：ADC 1536..2050 → 角度 0.0..360.0°   软限位 5.0..355.0°   CAL_FLAGS bit=1',
    'CAL_FLAGS = 0x1F  （bit0..4 → J1..J5，1 = 该路允许闭环输出）',
]


# ---------------------------------------------------------------------------
# 动画示教（⑥-e）：录制 / 保存 / 回放 / 绑定语音触发词
# ---------------------------------------------------------------------------
RE_ANIM_ST = re.compile(r'anim: rec=(\d) frames=(\d+) dur=(\d+)ms playing=(\d)')
RE_ANIM_ITEM = re.compile(r'anim: slot=(\d+) name=(\S+) frames=(\d+) dur=(\d+)ms kw=(\S+)')

#   kf: idx=0 ms=400 deg=175.0 0.0 30.5 0.0 90.0
RE_KF_ITEM = re.compile(r'kf:\s*idx=(\d+)\s+ms=(\d+)\s+deg=(.*)$')


def kw_encode(text):
    """语音触发词 → '@' + 连续 hex，例如 "拍拍手" → @e68b8de68b8de6898b。

    ★两种不能用的写法（都踩过）：
      1) 直接发原始 UTF-8 —— esp_console 只收可打印 ASCII，中文被整段丢掉；
      2) 发 "\\xNN"         —— esp_console_split_argv 会先处理反斜杠转义，
         "\\x" 在到达 argv 之前就没了，只剩 "e68b8d..." 被当普通文本存进 NVS，
         语音识别出"拍拍手"后 strstr 永远匹配不上（2026-10-21 实测：
         触发词栏显示成 e68b8de68b8de68b，喊话没反应）。
    设备侧 svo_unescape() 认这个 @ 前缀。
    """
    return '@' + text.encode('utf-8').hex()


class AnimWindow:
    """独立窗口，不动主界面布局（主界面已经很高了）。

    所有动作都只是发 `svo rec/anim ...` 命令；真正的录制与回放在 ESP32 上跑，
    关掉窗口不会中断正在进行的回放。
    """

    def __init__(self, app):
        self.app = app
        self.link = app.link
        self.win = tk.Toplevel(app.root)
        self.win.title('动画示教 · 关键帧 / 录制 / 回放 / 语音绑定')
        self.win.geometry('700x780')
        self.win.minsize(660, 700)

        self.name_var = tk.StringVar(value='demo')
        self.kw_var = tk.StringVar()
        self.stat_var = tk.StringVar(value='未连接串口')
        self.items = []
        self._last_sig = None
        self._buf_frames = 0      # 设备侧录制缓冲的帧数（用于删除时判断能否归零）

        self._build()
        self._tick()

    # ---------------- 界面 ----------------
    def _build(self):
        head = ttk.Frame(self.win, padding=(10, 8, 10, 2))
        head.pack(fill='x')
        ttk.Label(head, textvariable=self.stat_var, font=MONO).pack(side='left')

        # ---- ⓪ 关键帧 ----
        kf = ttk.LabelFrame(
            self.win, text='⓪ 关键帧（摆好姿态 → 抓取追加；多帧打包成一个动画并绑语音词）',
            padding=6)
        kf.pack(fill='x', padx=10, pady=(0, 4))

        k1 = ttk.Frame(kf)
        k1.pack(fill='x', pady=2)
        ttk.Button(k1, text='抓取当前姿态 → 追加', width=18,
                   command=self._kf_add).pack(side='left')
        ttk.Button(k1, text='更新选中帧', width=10,
                   command=self._kf_update).pack(side='left', padx=4)
        ttk.Button(k1, text='删除', width=6,
                   command=self._kf_del).pack(side='left')
        ttk.Button(k1, text='清空', width=6,
                   command=self._kf_clear).pack(side='left', padx=4)
        ttk.Label(k1, text='过渡:', foreground='#666').pack(side='left')
        self.kf_ms = tk.StringVar(value='400')
        ttk.Spinbox(k1, from_=50, to=5000, increment=50, width=6,
                    textvariable=self.kf_ms).pack(side='left', padx=2)
        ttk.Label(k1, text='ms', foreground='#666').pack(side='left')
        ttk.Button(k1, text='预览选中', width=9,
                   command=self._kf_goto).pack(side='left', padx=6)
        ttk.Button(k1, text='整段播放', width=9,
                   command=self._kf_play).pack(side='left')

        kcols = ('i', 'j1', 'j2', 'j3', 'j4', 'j5', 'ms')
        self.kf_tree = ttk.Treeview(kf, columns=kcols, show='headings', height=5,
                                    selectmode='browse')
        for c, t, w in (('i', '#', 36), ('j1', 'J1', 68), ('j2', 'J2', 68),
                        ('j3', 'J3', 68), ('j4', 'J4', 68), ('j5', 'J5', 68),
                        ('ms', '过渡ms', 64)):
            self.kf_tree.heading(c, text=t)
            self.kf_tree.column(c, width=w, anchor='center')
        self.kf_tree.pack(fill='x', pady=2)

        k2 = ttk.Frame(kf)
        k2.pack(fill='x', pady=2)
        ttk.Label(k2, text='保存为动画:').pack(side='left')
        self.kf_name = tk.StringVar(value='keyframe1')
        ttk.Entry(k2, textvariable=self.kf_name, width=12).pack(side='left', padx=4)
        ttk.Label(k2, text='语音触发词:').pack(side='left')
        self.kf_kw = tk.StringVar()
        ttk.Entry(k2, textvariable=self.kf_kw, width=12).pack(side='left', padx=4)
        ttk.Button(k2, text='保存到设备', width=11,
                   command=self._kf_save).pack(side='left', padx=4)
        ttk.Label(k2, text='（留空=不绑语音）', foreground='#666').pack(side='left', padx=6)

        k3 = ttk.Frame(kf)
        k3.pack(fill='x', pady=(4, 2))
        ttk.Button(k3, text='示例：拍拍手', width=13,
                   command=self._kf_demo_clap).pack(side='left')
        ttk.Button(k3, text='示例：扭一扭', width=13,
                   command=self._kf_demo_wiggle).pack(side='left', padx=6)
        self.clap_inv = tk.BooleanVar(value=False)
        ttk.Checkbutton(k3, text='反向', variable=self.clap_inv
                        ).pack(side='left', padx=(8, 2))
        ttk.Label(k3, text='拍手幅度:', foreground='#666').pack(side='left')
        self.clap_amp = tk.StringVar(value='25')
        ttk.Spinbox(k3, from_=5, to=60, increment=5, width=4,
                    textvariable=self.clap_amp).pack(side='left', padx=2)
        ttk.Label(k3, text='°   扭动幅度:', foreground='#666').pack(side='left')
        self.wiggle_amp = tk.StringVar(value='15')
        ttk.Spinbox(k3, from_=5, to=40, increment=5, width=4,
                    textvariable=self.wiggle_amp).pack(side='left', padx=2)
        ttk.Label(k3, text='°', foreground='#666').pack(side='left')

        k4 = ttk.Frame(kf)
        k4.pack(fill='x', pady=(0, 2))
        ttk.Label(k4,
                  text='两个示例都以【当前姿态】为基准做相对偏移，不会撞软限位；'
                       '生成后会覆盖关键帧缓冲并存成动画。',
                  foreground='#666').pack(side='left')

        rec = ttk.LabelFrame(self.win, text='① 示教录制（开始后 5 路会松开，用手摆动机器人）',
                             padding=8)
        rec.pack(fill='x', padx=10, pady=6)

        r1 = ttk.Frame(rec)
        r1.pack(fill='x', pady=2)
        ttk.Button(r1, text='开始录制', width=10,
                   command=self._rec_start).pack(side='left')
        ttk.Button(r1, text='停止录制', width=10,
                   command=self._rec_stop).pack(side='left', padx=6)
        ttk.Label(r1, text='保存为:').pack(side='left', padx=(10, 0))
        ttk.Entry(r1, textvariable=self.name_var, width=14).pack(side='left', padx=4)
        ttk.Button(r1, text='保存', width=8, command=self._save).pack(side='left')
        ttk.Button(r1, text='清空已录', width=10,
                   command=self._rec_clear).pack(side='left', padx=6)
        ttk.Label(r1, text='（最多 4 段，名字不要带空格）',
                  foreground='#666').pack(side='left', padx=8)

        lf = ttk.LabelFrame(self.win, text='② 已保存的动画', padding=6)
        lf.pack(fill='both', expand=True, padx=10, pady=4)

        cols = ('name', 'frames', 'dur', 'kw')
        self.tree = ttk.Treeview(lf, columns=cols, show='headings', height=7,
                                 selectmode='browse')
        for c, t, w in (('name', '名字', 150), ('frames', '帧数', 80),
                        ('dur', '时长', 100), ('kw', '语音触发词', 160)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=w, anchor='center' if c != 'name' else 'w')
        self.tree.pack(fill='both', expand=True, side='left')
        sb = ttk.Scrollbar(lf, orient='vertical', command=self.tree.yview)
        sb.pack(side='left', fill='y')
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.bind('<<TreeviewSelect>>', lambda e: self._on_pick())

        ops = ttk.Frame(self.win, padding=(10, 4))
        ops.pack(fill='x')
        ttk.Button(ops, text='▶ 播放', width=9,
                   command=self._play).pack(side='left')
        ttk.Button(ops, text='■ 中止回放', width=10,
                   command=lambda: self._send('svo anim stop')).pack(side='left', padx=6)
        ttk.Button(ops, text='删除', width=8,
                   command=self._delete).pack(side='left')

        bind = ttk.Frame(self.win, padding=(10, 4, 10, 10))
        bind.pack(fill='x')
        ttk.Label(bind, text='绑定语音触发词:').pack(side='left')
        ttk.Entry(bind, textvariable=self.kw_var, width=16).pack(side='left', padx=6)
        ttk.Button(bind, text='绑定到选中动画', width=16,
                   command=self._bind).pack(side='left')
        ttk.Label(bind, text='（之后说这个词就会播；留空 = 解绑）',
                  foreground='#666').pack(side='left', padx=8)

    # ---------------- 命令 ----------------
    def _send(self, cmd):
        if not self.link.is_open:
            messagebox.showwarning(APP_TITLE, '先在上位机主界面连接串口')
            return False
        self.link.submit(cmd, callback=lambda lines: None)
        return True

    # ---------------- 关键帧 ----------------
    def _kf_ms_val(self):
        try:
            return max(50, min(5000, int(float(self.kf_ms.get()))))
        except ValueError:
            return 400

    def _kf_sel(self):
        """返回选中行的 0 基序号；没选中返回 None。"""
        sel = self.kf_tree.selection()
        if not sel:
            return None
        try:
            return int(self.kf_tree.item(sel[0], 'values')[0]) - 1
        except (ValueError, IndexError):
            return None

    def _kf_add(self):
        if self._send('svo kf add %d' % self._kf_ms_val()):
            self.win.after(300, self._force_refresh)

    def _kf_update(self):
        i = self._kf_sel()
        if i is None:
            messagebox.showinfo(APP_TITLE, '先在下面的表里选中一帧')
            return
        if self._send('svo kf set %d %d' % (i, self._kf_ms_val())):
            self.win.after(300, self._force_refresh)

    def _kf_del(self):
        i = self._kf_sel()
        if i is None:
            messagebox.showinfo(APP_TITLE, '先选中一帧')
            return
        if self._send('svo kf del %d' % i):
            self.win.after(300, self._force_refresh)

    def _kf_clear(self):
        if messagebox.askyesno(APP_TITLE, '清空全部关键帧？\n（已保存到设备的动画不受影响）'):
            if self._send('svo kf clear'):
                self.win.after(300, self._force_refresh)

    def _kf_goto(self):
        i = self._kf_sel()
        if i is None:
            messagebox.showinfo(APP_TITLE, '先选中一帧')
            return
        self._send('svo kf goto %d' % i)

    def _kf_play(self):
        self._send('svo kf play %d' % self._kf_ms_val())

    def _kf_save(self):
        name = self.kf_name.get().strip()
        if not name:
            messagebox.showwarning(APP_TITLE, '给这段关键帧动画起个名字')
            return
        if ' ' in name:
            messagebox.showwarning(APP_TITLE, '名字里不要带空格')
            return
        kw = self.kf_kw.get().strip()
        # ★中文触发词必须编码成 @hex：直接发会被 console 丢掉，发 \xNN 会被 argv 吃掉
        arg = (' ' + kw_encode(kw)) if kw else ''
        if self._send('svo kf save %s%s' % (name, arg)):
            self.win.after(500, self._force_refresh)

    def _kf_demo_clap(self):
        """一键生成「拍拍手」关键帧动画。

        ★为什么以【当前实际姿态】为基准，而不是写死角度：
          每台机器的碳膜标定、软限位、装配角度都不同，写死 175° 换一台机器
          就会撞限位，从机还会把该路输出切断（POS_VALID 掉位）。
          用"基准 + 相对偏移"才可移植。

        ★合拢方向（J1/J5 谁加谁减）由机械装配决定，代码推断不出来 ——
          所以留了「反向」勾选框：先整段播放看，方向反了就勾上重新生成。

        ★只动 J1(右臂开合) / J5(左臂开合)。如果手臂是垂着的，先手动用
          `svo t 2 180` / `svo t 4 180` 之类把两臂摆到胸前再点生成。
        """
        st = getattr(self.app, 'last_st', None)
        if not st or not st.get('joints') or len(st['joints']) < JOINTS:
            messagebox.showwarning(
                APP_TITLE,
                '还没拿到从机状态。\n'
                '先确认主界面左上角显示"从机：在线"，再点一次。')
            return

        try:
            amp = max(5, min(60, int(float(self.clap_amp.get())))) * 10    # → 0.1°
        except ValueError:
            amp = 250
        inv = bool(self.clap_inv.get())

        cur = {}
        for j in range(1, JOINTS + 1):
            cur[j] = int(round(float(st['joints'][j]['p']) * 10)) % 3600

        def ng(a):
            return a % 3600

        s1 = -1 if inv else 1
        s5 = 1 if inv else -1
        shut = dict(cur)
        shut[1] = ng(cur[1] + s1 * amp)
        shut[5] = ng(cur[5] + s5 * amp)

        def frame(d):
            return ' '.join('%.1f' % (d[j] / 10.0) for j in range(1, JOINTS + 1))

        # 起手 → 合/开 × 3 → 回中
        seq = [(cur, 500)]
        for _ in range(3):
            seq.append((shut, 220))
            seq.append((cur, 260))
        seq.append((cur, 300))

        if not messagebox.askyesno(
                APP_TITLE,
                '按当前姿态生成「拍拍手」：\n\n'
                '基准  J1=%.1f  J2=%.1f  J3=%.1f  J4=%.1f  J5=%.1f\n'
                '合拢  J1 %s %d°   J5 %s %d°   （%s）\n'
                '共 %d 帧，会覆盖设备上的关键帧缓冲。\n\n'
                '继续？'
                % (cur[1] / 10.0, cur[2] / 10.0, cur[3] / 10.0, cur[4] / 10.0, cur[5] / 10.0,
                   '+' if s1 > 0 else '-', amp // 10,
                   '+' if s5 > 0 else '-', amp // 10,
                   '反向' if inv else '正向', len(seq))):
            return

        self._send('svo kf clear')
        for d, ms in seq:
            self._send('svo kf addv %s %d' % (frame(d), ms))
        self._send('svo kf save clap %s' % kw_encode('拍拍手'))

        self.kf_name.set('clap')
        self.kf_kw.set('拍拍手')
        self.app._log([
            '-- 已生成「拍拍手」：%d 帧，存为 clap（语音词：拍拍手）' % len(seq),
            '-- 下一步：点[整段播放]试跑；方向反了就勾"反向"再生成一次。',
        ])
        self.win.after(1500, self._force_refresh)

    def _kf_demo_wiggle(self):
        """一键生成「扭一扭」关键帧动画：头部左右扭 + 双臂上下摆。

        ★J2(左臂旋转) 与 J4(右臂旋转) 的方向是相反的：
            J2 减小 = 抬臂，J4 增大 = 抬臂。
          所以"两臂同抬"必须写成 J2−A / J4+A，直接同号会变成
          一只手举起来、另一只手垂下去，看着像故障。

        ★每个偏移都先夹进该关节的软限位（app.limits），
          贴着边界的姿态也不会发出越界目标 —— 越界会被从机夹住甚至切断输出。
        """
        st = getattr(self.app, 'last_st', None)
        if not st or not st.get('joints') or len(st['joints']) < JOINTS:
            messagebox.showwarning(
                APP_TITLE,
                '还没拿到从机状态。\n'
                '先确认主界面左上角显示"从机：在线"，再点一次。')
            return

        try:
            amp = max(5, min(40, int(float(self.wiggle_amp.get()))))
        except ValueError:
            amp = 15

        cur = {}
        for j in range(1, JOINTS + 1):
            cur[j] = int(round(float(st['joints'][j]['p']) * 10)) % 3600

        def ng(a):
            return a % 3600

        def off(j, delta_deg):
            """基准 + 偏移，夹进软限位，再归一化到 0..3600。"""
            lo, hi = self.app.limits[j]
            v = cur[j] + int(round(delta_deg * 10))
            lo10, hi10 = int(round(lo * 10)), int(round(hi * 10))
            if v < lo10:
                v = lo10
            if v > hi10:
                v = hi10
            return ng(v)

        # A 位：头往一侧、两臂同时抬起
        a = dict(cur)
        a[3] = off(3, +amp)      # 头部旋转
        a[2] = off(2, -amp)      # 左臂旋转：减小 = 抬
        a[4] = off(4, +amp)      # 右臂旋转：增大 = 抬

        # B 位：头往另一侧、两臂同时落下
        b = dict(cur)
        b[3] = off(3, -amp)
        b[2] = off(2, +amp)
        b[4] = off(4, -amp)

        # 「反向」勾选框对扭一扭同样有效：万一某台机器的 J2/J4 实际装配
        # 与这张实测表相反，勾上就能把两臂的抬/落方向调过来。
        if bool(self.clap_inv.get()):
            a[2], a[4] = off(2, +amp), off(4, -amp)
            b[2], b[4] = off(2, -amp), off(4, +amp)

        def frame(d):
            return ' '.join('%.1f' % (d[j] / 10.0) for j in range(1, JOINTS + 1))

        seq = [(cur, 400)]
        for _ in range(3):
            seq.append((a, 420))
            seq.append((b, 420))
        seq.append((cur, 500))

        if not messagebox.askyesno(
                APP_TITLE,
                '按当前姿态生成「扭一扭」：\n\n'
                '基准  J3(头)=%.1f  J2(左臂)=%.1f  J4(右臂)=%.1f\n'
                'A 位  头 %+.0f°   左臂抬 %+.0f°   右臂抬 %+.0f°\n'
                'B 位  头 %+.0f°   左臂落 %+.0f°   右臂落 %+.0f°\n'
                '共 %d 帧（约 %.1f 秒），会覆盖关键帧缓冲。\n\n'
                '继续？'
                % (cur[3] / 10.0, cur[2] / 10.0, cur[4] / 10.0,
                   amp, -amp, amp,
                   -amp, amp, -amp,
                   len(seq), sum(ms for _, ms in seq) / 1000.0)):
            return

        self._send('svo kf clear')
        for d, ms in seq:
            self._send('svo kf addv %s %d' % (frame(d), ms))
        self._send('svo kf save wiggle %s' % kw_encode('扭一扭'))

        self.kf_name.set('wiggle')
        self.kf_kw.set('扭一扭')
        self.app._log([
            '-- 已生成「扭一扭」：%d 帧，存为 wiggle（语音词：扭一扭）' % len(seq),
            '-- 下一步：点[整段播放]试跑；摆幅不满意就改"扭动幅度"再生成。',
        ])
        self.win.after(1500, self._force_refresh)

    def _apply_kf(self, lines):
        """把 `svo kf list` 的回显填进表格。只增删差异，保持选中不跳。"""
        keep = self._kf_sel()
        rows = []
        for ln in lines:
            m = RE_KF_ITEM.search(strip_ansi(ln))
            if not m:
                continue
            deg = m.group(3).split()
            if len(deg) != JOINTS:
                continue
            rows.append((int(m.group(1)) + 1, *deg, m.group(2)))

        self.kf_tree.delete(*self.kf_tree.get_children())
        for r in rows:
            self.kf_tree.insert('', 'end', values=r)

        if keep is not None:
            items = self.kf_tree.get_children()
            if 0 <= keep < len(items):
                self.kf_tree.selection_set(items[keep])

    def _rec_start(self):
        if self._send('svo rec start'):
            self.win.after(200, self._force_refresh)

    def _rec_stop(self):
        if self._send('svo rec stop'):
            self.win.after(300, self._force_refresh)

    def _rec_clear(self):
        """清空设备上的录制缓冲（frames 归零）。

        保存/删除动画都不会动缓冲，所以删完还显示"已录 XX 帧"是正常的 ——
        那个数字描述的是缓冲，不是文件列表。想归零就点这里。
        """
        if self._send('svo rec clear'):
            self._buf_frames = 0
            self.win.after(200, self._force_refresh)

    def _save(self):
        name = self.name_var.get().strip()
        if not name:
            messagebox.showwarning(APP_TITLE, '给这段动画起个名字')
            return
        if ' ' in name:
            messagebox.showwarning(APP_TITLE, '名字里不要带空格')
            return
        if self._send('svo anim save %s' % name):
            self.win.after(400, self._force_refresh)

    def _selected(self):
        sel = self.tree.selection()
        if not sel:
            messagebox.showinfo(APP_TITLE, '先在列表里选一段动画')
            return None
        vals = self.tree.item(sel[0], 'values')
        return vals[0] if vals else None

    def _play(self):
        name = self._selected()
        if name:
            self._send('svo anim play %s' % name)

    def _delete(self):
        name = self._selected()
        if not name:
            return
        if not messagebox.askyesno(APP_TITLE, '删除动画 "%s"？' % name):
            return
        item = next((it for it in self.items if it[0] == name), None)
        if self._send('svo anim del %s' % name):
            # 缓冲里如果就是刚删掉的这一段（帧数一致），顺手清空 ——
            # 否则界面会一直显示"已录 XX 帧"，看起来像没删干净。
            # 帧数不同说明缓冲里是另一段还没保存的录制，不能动它。
            if item and self._buf_frames == item[1]:
                self._send('svo rec clear')
            self.win.after(400, self._force_refresh)

    def _bind(self):
        name = self._selected()
        if not name:
            return
        kw = self.kw_var.get().strip()
        if ' ' in kw:
            messagebox.showwarning(APP_TITLE, '触发词里不要带空格')
            return
        # ★中文必须编码：原来这里是裸发的，设备只收到空串，绑了个寂寞。
        # 空触发词在固件里是"解绑"，用 '-' 占位。
        cmd = 'svo anim bind %s %s' % (name, kw_encode(kw) if kw else '-')
        if self._send(cmd):
            self.kw_var.set('')
            self.win.after(400, self._force_refresh)

    # ---------------- 轮询 ----------------
    def _force_refresh(self):
        self._last_sig = None

    def _tick(self):
        if not self.win.winfo_exists():
            return
        if self.link.is_open:
            self.link.submit('svo kf list',
                             callback=lambda lines: self.win.after(
                                 0, lambda: self._apply_kf(lines)))
            self.link.submit('svo anim st',
                             callback=lambda lines: self.win.after(
                                 0, lambda: self._on_st(lines)))
            self.link.submit('svo anim list',
                             callback=lambda lines: self.win.after(
                                 0, lambda: self._on_list(lines)))
        else:
            self.stat_var.set('未连接串口')
        self.win.after(500, self._tick)

    def _on_st(self, lines):
        st = None
        for ln in lines:
            m = RE_ANIM_ST.search(ln)
            if m:
                st = m.groups()
        if not st:
            return
        rec, frames, dur, playing = st
        self._buf_frames = int(frames)
        state = '● 录制中' if rec == '1' else ('▶ 回放中' if playing == '1' else '待机')
        # "已录"指的是录制缓冲，不是已保存的动画列表 —— 点"清空已录"才会归零
        self.stat_var.set('%s   已录 %s 帧 / %s ms（缓冲）' % (state, frames, dur))

    def _on_list(self, lines):
        items = []
        for ln in lines:
            m = RE_ANIM_ITEM.search(ln)
            if m:
                items.append((m.group(2), int(m.group(3)), int(m.group(4)), m.group(5)))

        sig = tuple(items)
        if sig == self._last_sig:
            return
        self._last_sig = sig
        self.items = items

        keep = self.tree.selection()
        keep_name = self.tree.item(keep[0], 'values')[0] if keep else None

        self.tree.delete(*self.tree.get_children())
        for name, frames, dur, kw in items:
            self.tree.insert('', 'end',
                             values=(name, frames, '%.1fs' % (dur / 1000.0),
                                     '—' if kw == '-' else kw))
        if keep_name:
            for iid in self.tree.get_children():
                if self.tree.item(iid, 'values')[0] == keep_name:
                    self.tree.selection_set(iid)
                    break

    def _on_pick(self):
        sel = self.tree.selection()
        if not sel:
            return
        vals = self.tree.item(sel[0], 'values')
        if len(vals) >= 4:
            self.name_var.set(vals[0])
            kw = '' if vals[3] == '—' else vals[3]
            # ★旧版本把中文编码坏了，NVS 里留下的是一长串纯 hex 文本
            #   （例如 e68b8de68b8de68b）。这里直接当空处理，
            #   免得用户点"绑定"时把垃圾再编码一遍存回去。
            if len(kw) >= 16 and all(c in '0123456789abcdefABCDEF' for c in kw):
                kw = ''
            self.kw_var.set(kw)


def selftest():
    ok = True
    st = parse_status(SAMPLE_ST)
    checks = [
        ('online', st is not None and st['online'] is True),
        ('version', st and st['version'] == EXPECT_FW),
        ('status', st and st['status'] == 0x91),
        ('dirmask', st and st['dir_mask'] == 0x04),
        ('3 joints parsed', st and len(st['joints']) == 3),
        ('J1 t', st and st['joints'][1]['t'] == 175.1),
        ('J1 adc', st and st['joints'][1]['adc'] == 1823),
        ('J1 pos_valid', st and st['joints'][1]['pos_valid'] is True),
        ('J2 pos_valid=False', st and st['joints'][2]['pos_valid'] is False),
        ('J2 duty=0', st and st['joints'][2]['duty'] == 0),
        ('J3 stalled', st and st['joints'][3]['stalled'] is True),
        ('J3 duty=-1500', st and st['joints'][3]['duty'] == -1500),
    ]
    cal = parse_cal(SAMPLE_CAL)
    checks += [
        ('cal joint', cal and cal['joint'] == 5),
        ('cal adc', cal and (cal['adc_min'], cal['adc_max']) == (1536, 2050)),
        ('cal lim', cal and (cal['lim_min'], cal['lim_max']) == (5.0, 355.0)),
        ('calflags', parse_calflags(SAMPLE_CAL) == 0x1F),
        ('dirmask 状态行', parse_dirmask(SAMPLE_ST) == 0x04),
        ('dirmask 读回带空格', parse_dirmask(
            ['DIR_MASK = 0x0F  （bit0..bit4 → J1..J5，1 = 该路取反）']) == 0x0F),
        ('servo pwr 开', parse_servo_pwr(['用法：svo pwr <0|1>   当前舵机 5V = 开']) is True),
        ('servo pwr 关', parse_servo_pwr(['用法：svo pwr <0|1>   当前舵机 5V = 关']) is False),
        # 运动范围夹紧：滑块到头 / 手输越界 / 上下限写反，三种都要兜住
        ('clamp 内', clamp_range(120.0, 20.0, 300.0) == 120.0),
        ('clamp 下越界', clamp_range(0.0, 20.0, 300.0) == 20.0),
        ('clamp 上越界', clamp_range(355.0, 20.0, 300.0) == 300.0),
        ('clamp 上下写反', clamp_range(10.0, 300.0, 20.0) == 20.0),
    ]
    for name, good in checks:
        print('%-22s %s' % (name, 'OK' if good else 'FAIL'))
        ok = ok and good
    print('\n解析器自测：%s' % ('全部通过' if ok else '有失败项'))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=APP_TITLE)
    ap.add_argument('--port', help='串口名，如 COM33')
    ap.add_argument('--auto', action='store_true',
                    help='自动挑一个 USB 串口并连接（跳过蓝牙虚拟口）')
    ap.add_argument('--list', action='store_true', help='列出串口后退出')
    ap.add_argument('--selftest', action='store_true', help='只跑解析器自测')
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    if args.list:
        if list_ports is None:
            print('缺少 pyserial：pip install pyserial')
            return 2
        for p in sorted(list_ports.comports(), key=lambda x: x.device):
            print('%-8s %s' % (p.device, p.description))
        return 0

    if serial is None:
        print('缺少 pyserial：pip install pyserial')
        return 2
    if tk is None:
        print('当前 Python 没有 tkinter，无法启动界面')
        return 2

    port = args.port
    if not port and args.auto:
        port = pick_port()
        print('--auto 选中：%s' % (port if port else '（没找到 USB 串口，进界面手动选）'))

    root = tk.Tk()
    TunerApp(root, port)
    root.mainloop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
