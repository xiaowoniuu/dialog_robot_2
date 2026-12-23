#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
expression_studio.py —— 表情动画测试台（PC 上模拟设备屏幕）

左边是 320x170 圆角屏的 1:1 复刻，右边/下面是全部 18 个表情的缩略图，
点哪个就播哪个（带和固件一致的"合眼 → 换形 → 睁眼"过渡）。

★为什么能当"测试台"用：
   * 绘制参数是照着 main/face.c 一条条抄的（圆角矩形/光晕/弧线/心形/螺旋…），
     不是另画一套风格。
   * 帧动画不靠复刻：直接解析 main/anim/<表情>.h 里的 2bpp 帧数组，
     解码后播放 —— 和烧进设备的字节完全一致。
   * 呼吸浮动、自动眨眼、视线游移都按固件的时间常数走。

★改表情（和 StartAnimStudio 串起来了）：
   选中某个表情 → 点【编辑「XX」的动画…】（或双击缩略图）
   → 内嵌的动画编辑台打开，目标表情就是它
   → 转好点【装入该表情的帧数据】
   → 这里立刻重读帧数据、重做缩略图并播放新表情（不用重启）。
   每个表情各存一份 main/anim/<表情>.h，改一个不会影响别的。

★和设备屏幕联动：
   「设备联动」那一行选串口 → 【连接】→ 之后点哪个表情，设备就跟着换哪张脸
   （发的是 `face <名字> hold`，锁定不回落；断开时自动发 `face auto` 松开）。
   用来对照"PC 复刻"和真实屏幕到底差在哪。需要 pyserial：pip install pyserial。

启动：
    双击 StartExpressionStudio.bat
    或 python tools/expression_studio.py
"""

from __future__ import annotations

import json
import math
import re
import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

import numpy as np
from PIL import Image, ImageDraw, ImageTk

# ---------------------------------------------------------------- 主题常量
# 与 main/face.c 顶部完全对应
W, H = 320, 170
CORNER_R = 50                     # APP_CORNER_RADIUS

BG = (4, 8, 12)
# ★2026-11-01：face.c 已从"青色霓虹"改成"亮白主体 + 中性暗灰光晕"，
#   预览同步，否则调试台看到的颜色和屏幕上的不一样。
MAIN = (235, 250, 250)
GLOW = (38, 42, 46)
WHITE = (235, 250, 250)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

sys.path.insert(0, str(HERE))
import studio_common as S          # 表情表 / 头文件解析 / 部署 / 会话记忆

TRANS_CLOSE = 90                  # ms
TRANS_OPEN = 140

# ---------------------------------------------------------------- 表情表
# 顺序 = face.h 里的枚举顺序，名字 = app_cli.c 里的命令名
EXPRESSIONS = S.EXPRESSIONS
EXPR_KEYS = S.EXPR_KEYS

# expr_base_open()
BASE_OPEN = {
    "suspicious": 0.35, "sleepy": 0.45, "sleep": 0.03, "angry": 0.50,
    "sad": 0.60, "pout": 0.60, "smug": 0.50, "sparkle": 1.00,
}

# ---------------------------------------------------------------- 设备联动
# 这台测试台原本只在自己窗口里"模拟"设备屏幕。联动之后，点哪张脸设备就真换哪张，
# 用来对照两边到底一不一样（配色、帧数据、开合度都可能不同步）。
#
# ★走的是设备的 esp_console（同一个 UART0），发的是 `face <名字> hold`：
#   hold = 锁定，不自己过期。默认的 `face <名字>` 只保持 6 秒，
#   刚点上就掉回去，根本没法对照。
DEV_STATE = S.OUT_ROOT / ".device.json"
DEV_BAUD = 115200
DEV_PORT_HINT = re.compile(r"CH34|CP210|USB-SERIAL|USB JTAG|ESP32|Silicon", re.I)


def load_device_port() -> str:
    try:
        return json.loads(DEV_STATE.read_text(encoding="utf-8")).get("port", "")
    except Exception:
        return ""


def save_device_port(port: str) -> None:
    try:
        DEV_STATE.parent.mkdir(parents=True, exist_ok=True)
        DEV_STATE.write_text(json.dumps({"port": port}, ensure_ascii=False), encoding="utf-8")
    except Exception:
        pass


class DeviceLink:
    """把 `face …` 命令发到设备串口（缺 pyserial 时只是用不了，不影响其它功能）。"""

    def __init__(self):
        self._ser = None
        self.port = ""

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    @staticmethod
    def ports() -> list[str]:
        try:
            from serial.tools import list_ports
        except Exception:
            return []
        return [p.device for p in list_ports.comports()]

    @staticmethod
    def autodetect() -> str:
        try:
            from serial.tools import list_ports
        except Exception:
            return ""
        for p in list_ports.comports():
            blob = f"{p.device} {p.description or ''} {p.hwid or ''}"
            if DEV_PORT_HINT.search(blob):
                return p.device
        return ""

    def open(self, port: str) -> None:
        import serial                  # 缺了就抛 ImportError，由界面提示装 pyserial

        ser = serial.Serial(port, DEV_BAUD, timeout=0, write_timeout=1)
        ser.reset_input_buffer()
        self._ser = ser
        self.port = port

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def send(self, cmd: str) -> bool:
        if not self.is_open:
            return False
        try:
            self._ser.write((cmd + "\r\n").encode("utf-8"))
            self._ser.flush()
            # 设备日志也走这个口：不读就要定期丢掉，否则驱动缓冲会一直涨
            self._ser.reset_input_buffer()
            return True
        except Exception:
            self.close()
            return False


def base_open(key: str) -> float:
    if is_anim(key):               # 帧动画自带表情，不需要开合（同 face.c）
        return 1.00
    return BASE_OPEN.get(key, 1.00)


# ---------------------------------------------------------------- 画布原语
class Screen:
    """1:1 复刻 gfx.c 的填充语义（矩形含端点、圆用扫描线近似）。"""

    def __init__(self, w: int = W, h: int = H):
        self.w, self.h = w, h
        self.im = Image.new("RGB", (w, h), (0, 0, 0))
        self.d = ImageDraw.Draw(self.im)

    # ---- 基础 ----
    def clear(self):
        self.d.rectangle([0, 0, self.w - 1, self.h - 1], fill=BG)

    def rect(self, x, y, w, h, c):
        if w <= 0 or h <= 0:
            return
        self.d.rectangle([x, y, x + w - 1, y + h - 1], fill=c)

    def circle(self, cx, cy, r, c):
        if r <= 0:
            return
        self.d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=c)

    def round_rect(self, x, y, w, h, r, c):
        if w <= 0 or h <= 0:
            return
        r = min(r, w // 2, h // 2)
        if r <= 0:
            self.rect(x, y, w, h, c)
            return
        self.d.rounded_rectangle([x, y, x + w - 1, y + h - 1], radius=r, fill=c)

    # ---- 弧线 / 斜线 / 点列 ----
    def stroke_arc(self, cx, cy, w, depth, t, c, smile: bool):
        half = w // 2
        if half == 0:
            return
        for x in range(-half, half + 1, 2):
            nx = x / half
            off = int((1.0 - nx * nx) * depth)
            self.rect(cx + x, cy + off if smile else cy - off, 2, t, c)

    def slant(self, x0, y0, x1, y1, t, c):
        dx, dy = x1 - x0, y1 - y0
        steps = max(abs(dx), abs(dy))
        if steps == 0:
            return
        for i in range(0, steps + 1, 2):
            self.rect(x0 + int(dx * i / steps), y0 + int(dy * i / steps), 3, t, c)

    def arc_pts(self, cx, cy, r, a0, a1, t, c):
        a = a0
        while a <= a1:
            self.rect(cx + int(r * math.cos(a)) - t // 2,
                      cy + int(r * math.sin(a)) - t // 2, t, t, c)
            a += 0.07

    # ---- 带光晕版 ----
    def glow_round_rect(self, x, y, w, h, r, c):
        self.round_rect(x - 4, y - 4, w + 8, h + 8, r + 4, GLOW)
        self.round_rect(x, y, w, h, r, c)

    def glow_circle(self, cx, cy, r, c):
        self.circle(cx, cy, r + 3, GLOW)
        self.circle(cx, cy, r, c)

    def glow_arc(self, cx, cy, w, depth, t, c, smile: bool):
        self.stroke_arc(cx, cy, w, depth, t + 4, GLOW, smile)
        self.stroke_arc(cx, cy, w, depth, t, c, smile)

    def glow_slant(self, x0, y0, x1, y1, t, c):
        self.slant(x0, y0, x1, y1, t + 4, GLOW)
        self.slant(x0, y0, x1, y1, t, c)

    def heart(self, cx, cy, s, c):
        r = s // 2
        self.circle(cx - r // 2 - 1, cy - r // 2, r // 2 + 2, GLOW)
        self.circle(cx + r // 2 + 1, cy - r // 2, r // 2 + 2, GLOW)
        self.circle(cx - r // 2 - 1, cy - r // 2, r // 2, c)
        self.circle(cx + r // 2 + 1, cy - r // 2, r // 2, c)
        tri_h = s - r // 2
        for i in range(tri_h):
            ww = int((tri_h - i) / tri_h * s)
            self.rect(cx - ww // 2, cy - r // 2 + i, ww, 1, c)


# ---------------------------------------------------------------- 帧数据
class Frames:
    """解析 main/anim/<表情>.h：2bpp 索引图 + RGB565 调色板。"""

    def __init__(self, key: str):
        self.key = key
        self.ok = False
        self.w = self.h = 0
        self.x = self.y = 0
        self.ms = 67
        self.count = 0
        self.images: list[Image.Image] = []

    def load(self, path: Path) -> bool:
        self.ok = False
        self.images.clear()
        if not path.exists():
            return False
        txt = path.read_text(encoding="utf-8", errors="replace")
        h = S.parse_frames_header(txt, self.key)

        self.w, self.h = h["w"], h["h"]
        self.x, self.y = h["x"], h["y"]
        self.ms = h["ms"] or 67
        self.count = h["count"]
        if not (self.w and self.h and self.count):
            return False
        stride = (self.w + 3) // 4

        # 调色板（4 位 hex）
        mp = re.search(rf"{self.key}_pal\s*\[\s*4\s*\]\s*=\s*\{{(.*?)\}}", txt, re.S)
        if not mp:
            return False
        pal565 = [int(v, 16) for v in re.findall(r"0x([0-9A-Fa-f]{4})", mp.group(1))]
        if len(pal565) < 4:
            return False
        pal = np.array([self._rgb565(v) for v in pal565], dtype=np.uint8)

        # 帧数据（2 位 hex，只取 <key>_frames 数组块）
        start = txt.find(f"{self.key}_frames[")
        if start < 0:
            return False
        start = txt.find("{", start)
        body = txt[start:]
        data = bytes(int(v, 16) for v in re.findall(r"\b0x([0-9A-Fa-f]{2})\b", body))

        need = self.count * stride * self.h
        if len(data) < need:
            return False

        a = np.frombuffer(data[:need], dtype=np.uint8).reshape(self.count, self.h, stride)
        idx = np.stack([(a >> s) & 0x03 for s in (6, 4, 2, 0)], axis=-1)
        idx = idx.reshape(self.count, self.h, stride * 4)[:, :, :self.w]
        for f in range(self.count):
            self.images.append(Image.fromarray(pal[idx[f]], "RGB"))
        self.ok = True
        return True

    @staticmethod
    def _rgb565(v: int) -> tuple[int, int, int]:
        r, g, b = (v >> 11) & 0x1F, (v >> 5) & 0x3F, v & 0x1F
        return (r * 255 // 31, g * 255 // 63, b * 255 // 31)


FRAME_SETS: dict[str, Frames] = {}


def reload_frames() -> dict[str, Frames]:
    """重扫 main/anim/*.h：每个装过动画的表情一份解码结果。"""
    FRAME_SETS.clear()
    for key in S.installed_keys():
        fs = Frames(key)
        if fs.load(S.slot_path(key)):
            FRAME_SETS[key] = fs
    return FRAME_SETS


def is_anim(key: str) -> bool:
    """该表情是否整段由位图帧绘制（= main/anim/<表情>.h 存在，会被打包进 anim.bin）。"""
    fs = FRAME_SETS.get(key)
    return bool(fs and fs.ok)


# ---------------------------------------------------------------- 表情绘制
def eye_oval(scr: Screen, cx, cy, w, h, open_):
    if open_ < 0.12:
        scr.rect(cx - w // 2 - 3, cy - 5, w + 6, 10, GLOW)
        scr.rect(cx - w // 2, cy - 2, w, 5, MAIN)
        return
    ey = cy - h // 2 + int(h * (1.0 - open_))
    eh = int(h * open_)
    r = min(w // 2, eh // 2)
    scr.glow_round_rect(cx - w // 2, ey, w, eh, r, MAIN)


def eye_arc(scr, cx, cy, w, depth, t):
    scr.glow_arc(cx, cy, w, depth, t, MAIN, False)


def eye_chevron(scr, cx, cy, w, h, tip_left: bool):
    outx = cx + w // 2 if tip_left else cx - w // 2
    tipx = cx - w // 2 if tip_left else cx + w // 2
    scr.glow_slant(outx, cy - h // 2, tipx, cy, 6, MAIN)
    scr.glow_slant(outx, cy + h // 2, tipx, cy, 6, MAIN)


def eye_spiral(scr, cx, cy, max_r):
    steps = 6.0 * 3.14159
    a = 0.0
    while a < steps:
        r = int(a / steps * max_r)
        scr.rect(cx + int(r * math.cos(a)) - 2, cy + int(r * math.sin(a)) - 2, 5, 5, MAIN)
        a += 0.10


def mouth_flat(scr, cx, cy, w):
    scr.rect(cx - w // 2 - 3, cy - 4, w + 6, 10, GLOW)
    scr.rect(cx - w // 2, cy - 2, w, 5, MAIN)


def mouth_smile(scr, cx, cy, w, depth):
    scr.glow_arc(cx, cy, w, depth, 7, MAIN, True)


def mouth_frown(scr, cx, cy, w, depth):
    scr.glow_arc(cx, cy, w, depth, 7, MAIN, False)


def mouth_open(scr, cx, cy, w, h):
    r = h // 2 - 2
    r = min(r, w // 2)
    r = max(r, 4)
    scr.glow_round_rect(cx - w // 2, cy - h // 2, w, h, r, MAIN)


def mouth_3(scr, cx, cy):
    scr.arc_pts(cx - 5, cy - 6, 7, -1.5, 1.5, 5, MAIN)
    scr.arc_pts(cx - 5, cy + 7, 9, -1.5, 1.5, 5, MAIN)


def mouth_grit(scr, cx, cy):
    n, bw, gap = 7, 4, 3
    total = n * bw + (n - 1) * gap
    for i in range(n):
        scr.rect(cx - total // 2 + i * (bw + gap), cy - 7, bw, 14, MAIN)


def mouth_squiggle(scr, cx, cy, w):
    half = w // 2
    if half == 0:
        return
    for x in range(-half, half + 1, 2):
        scr.rect(cx + x, cy + int(math.sin(x / half * 6.2832) * 4.0), 2, 6, MAIN)


def icon_bulb(scr, cx, cy):
    scr.glow_circle(cx, cy - 4, 12, MAIN)
    scr.rect(cx - 5, cy + 8, 10, 4, MAIN)
    scr.rect(cx - 4, cy + 13, 8, 3, MAIN)
    scr.glow_slant(cx - 18, cy - 12, cx - 13, cy - 9, 3, MAIN)
    scr.glow_slant(cx + 13, cy - 9, cx + 18, cy - 12, 3, MAIN)
    scr.glow_slant(cx, cy - 20, cx, cy - 15, 3, MAIN)
    scr.glow_slant(cx - 22, cy, cx - 16, cy, 3, MAIN)
    scr.glow_slant(cx + 16, cy, cx + 22, cy, 3, MAIN)


def draw_eyes(scr, e, lx, rx, ey, look_x, look_y, open_):
    if e in ("happy", "enjoy"):
        eye_arc(scr, lx, ey, 52, 15, 8)
        eye_arc(scr, rx, ey, 52, 15, 8)
    elif e == "bliss":
        eye_arc(scr, lx, ey, 54, 16, 9)
        eye_arc(scr, rx, ey, 54, 16, 9)
    elif e == "smug":
        eye_arc(scr, lx, ey, 40, 12, 7)
        eye_oval(scr, rx, ey + look_y, 44, 50, open_)
    elif e == "confused":
        eye_oval(scr, lx + look_x, ey + look_y, 46, 50, open_)
        eye_oval(scr, rx + look_x, ey + look_y, 46, 50, open_)
    elif e == "suspicious":
        eye_oval(scr, lx + look_x + 6, ey, 50, 56, open_)
        eye_oval(scr, rx + look_x + 6, ey, 50, 56, open_)
    elif e == "surprised":
        eye_oval(scr, lx + look_x, ey + look_y, 54, 60, open_)
        eye_oval(scr, rx + look_x, ey + look_y, 54, 60, open_)
    elif e == "shocked":
        eye_oval(scr, lx + look_x, ey + look_y, 30, 34, open_)
        eye_oval(scr, rx + look_x, ey + look_y, 30, 34, open_)
    elif e == "sleepy":
        eye_oval(scr, lx + look_x, ey, 52, 58, open_)
        eye_oval(scr, rx + look_x, ey, 52, 58, open_)
    elif e == "sleep":
        scr.rect(lx - 30, ey - 4, rx - lx + 60, 10, GLOW)
        scr.rect(lx - 28, ey - 2, rx - lx + 56, 5, MAIN)
    elif e == "angry":
        scr.glow_slant(lx - 32, ey - 48, lx + 24, ey - 30, 8, MAIN)
        scr.glow_slant(rx - 24, ey - 30, rx + 32, ey - 48, 8, MAIN)
        eye_oval(scr, lx + look_x, ey + 4, 46, 50, open_)
        eye_oval(scr, rx + look_x, ey + 4, 46, 50, open_)
    elif e == "sad":
        eye_oval(scr, lx + look_x, ey + 6, 50, 56, open_)
        eye_oval(scr, rx + look_x, ey + 6, 50, 56, open_)
    elif e == "pout":
        eye_oval(scr, lx + look_x, ey, 50, 56, open_)
        eye_oval(scr, rx + look_x, ey, 50, 56, open_)
    elif e == "grit":
        eye_chevron(scr, lx, ey, 44, 42, False)
        eye_chevron(scr, rx, ey, 44, 42, True)
    elif e == "idea":
        eye_arc(scr, lx, ey, 44, 12, 7)
        eye_arc(scr, rx, ey, 44, 12, 7)
    elif e == "dizzy":
        eye_spiral(scr, lx, ey, 18)
        eye_spiral(scr, rx, ey, 18)
    elif e == "love":
        scr.heart(lx, ey, 46, MAIN)
        scr.heart(rx, ey, 46, MAIN)
    elif e == "sparkle":
        # 帧动画槽被别的表情占走时，星星眼退回弯眼兜底（与 face.c 一致）
        eye_arc(scr, lx, ey, 46, 12, 7)
        eye_arc(scr, rx, ey, 46, 12, 7)
    else:
        eye_oval(scr, lx + look_x, ey + look_y, 52, 58, open_)
        eye_oval(scr, rx + look_x, ey + look_y, 52, 58, open_)


def draw_mouth(scr, e, cx, mY):
    if e == "sparkle":
        mouth_smile(scr, cx, mY, 60, 14)   # 兜底（与 face.c 一致）
        return
    if e in ("neutral",):
        mouth_flat(scr, cx, mY, 40)
    elif e == "happy":
        mouth_open(scr, cx, mY, 52, 24)
    elif e == "bliss":
        mouth_open(scr, cx, mY, 68, 32)
    elif e in ("smug",):
        mouth_squiggle(scr, cx, mY, 44)
    elif e == "confused":
        mouth_squiggle(scr, cx, mY, 48)
    elif e == "suspicious":
        mouth_flat(scr, cx, mY, 36)
    elif e == "surprised":
        scr.glow_circle(cx, mY, 10, MAIN)
    elif e == "shocked":
        scr.glow_round_rect(cx - 20, mY - 17, 40, 34, 6, MAIN)
    elif e == "sleepy":
        mouth_smile(scr, cx, mY, 32, 8)
    elif e == "sleep":
        scr.glow_arc(cx, mY, 20, 6, 5, MAIN, False)
    elif e == "angry":
        mouth_frown(scr, cx, mY, 46, 10)
    elif e == "sad":
        mouth_frown(scr, cx, mY, 58, 13)
    elif e == "pout":
        mouth_3(scr, cx, mY)
    elif e == "grit":
        mouth_grit(scr, cx, mY)
    elif e == "idea":
        icon_bulb(scr, cx, mY - 4)
    elif e == "dizzy":
        mouth_squiggle(scr, cx, mY, 46)
    elif e in ("love", "enjoy"):
        mouth_smile(scr, cx, mY, 66, 15)
    else:
        mouth_flat(scr, cx, mY, 40)


def draw_face(scr: Screen, key: str, open_, dy, look_x, look_y, frame: int | None = None):
    """按 face_draw() 的版面把一帧画进 scr。frame 只在帧动画表情上有意义。"""
    cx = W // 2
    gap = int(W * 0.215)
    ey = int(H * 0.40) + dy
    mY = int(H * 0.74) + dy
    lx, rx = cx - gap, cx + gap

    fs = FRAME_SETS.get(key)
    if fs is not None:
        if fs.ok:
            f = frame if frame is not None else 0
            scr.im.paste(fs.images[f % fs.count], (fs.x, fs.y))
        else:
            scr.d.text((cx - 40, ey - 6), "NO FRAMES", fill=MAIN)
        return

    draw_eyes(scr, key, lx, rx, ey, look_x, look_y, open_)
    draw_mouth(scr, key, cx, mY)


# ---------------------------------------------------------------- 圆角遮罩
_MASK_CACHE: dict[tuple[int, int, int], Image.Image] = {}


def corner_mask(w: int, h: int, r: int) -> Image.Image:
    key = (w, h, r)
    if key not in _MASK_CACHE:
        m = Image.new("L", (w, h), 0)
        ImageDraw.Draw(m).rounded_rectangle([0, 0, w - 1, h - 1], radius=r, fill=255)
        _MASK_CACHE[key] = m
    return _MASK_CACHE[key]


def apply_corner(im: Image.Image) -> Image.Image:
    out = Image.new("RGB", im.size, (0, 0, 0))
    out.paste(im, (0, 0), corner_mask(im.width, im.height, CORNER_R))
    return out


# ---------------------------------------------------------------- 播放器
class Player:
    """复刻 face_update()/face_draw() 的状态机（过渡、眨眼、视线、呼吸）。"""

    def __init__(self):
        self.expr = "neutral"
        self.t = 0.0
        self.open = 1.0

        self.blinking = False
        self.blink_t = 0.0
        self.next_blink = 2500.0

        self.look = [0.0, 0.0]
        self.look_t = [0.0, 0.0]
        self.next_look = 1200.0

        self.transition = False
        self.target = "neutral"
        self.tr_phase = 0
        self.tr_t = 0.0
        self.tr_from = 1.0
        self.anim_t0 = 0.0          # 帧动画本轮起点

        self.auto_blink = True
        self.breathe = True
        self.wander = True

        self.scr = Screen()

    # ---- 交互 ----
    def set_expression(self, key: str):
        if key == self.expr and not self.transition:
            return
        if self.transition:
            self.target = key
            return
        self.target = key
        self.transition = True
        self.tr_phase = 1
        self.tr_t = 0.0
        self.tr_from = self.open

    def blink_once(self):
        if not self.blinking and not is_anim(self.expr):
            self.blinking = True
            self.blink_t = 0.0

    # ---- 推进 ----
    def update(self, dt: float):
        self.t += dt

        if self.transition:
            self.tr_t += dt
            if self.tr_phase == 2 and self.target != self.expr:
                self.tr_phase = 1
                self.tr_t = 0.0
                self.tr_from = self.open

            to = base_open(self.target)
            if self.tr_phase == 1:
                if self.tr_t >= TRANS_CLOSE:
                    self.open = 0.0
                    self.expr = self.target
                    if is_anim(self.expr):
                        self.anim_t0 = self.t
                    self.tr_phase = 2
                    self.tr_t = 0.0
                else:
                    self.open = self.tr_from * (1.0 - self.tr_t / TRANS_CLOSE)
            else:
                if self.tr_t >= TRANS_OPEN:
                    self.open = to
                    self.transition = False
                    self.tr_phase = 0
                else:
                    self.open = to * (self.tr_t / TRANS_OPEN)

        elif self.blinking:
            self.blink_t += dt
            base = base_open(self.expr)
            if self.blink_t < 70:
                self.open = base * (1.0 - self.blink_t / 70.0)
            elif self.blink_t < 160:
                self.open = base * ((self.blink_t - 70) / 90.0)
            else:
                self.blinking = False
                self.blink_t = 0.0
                self.open = base

        else:
            target = base_open(self.expr)
            k = min(1.0, dt * 0.02)
            self.open += (target - self.open) * k

        # 眨眼调度
        if self.auto_blink and not self.blinking and not self.transition \
                and not is_anim(self.expr) and base_open(self.expr) > 0.20:
            self.next_blink -= dt
            if self.next_blink <= 0:
                self.blinking = True
                self.blink_t = 0.0
                self.next_blink = 1800 + (self.t * 37) % 3700

        # 视线游移
        if self.wander:
            self.next_look -= dt
            if self.next_look <= 0:
                self.look_t = [((self.t * 13) % 23) - 11, ((self.t * 7) % 13) - 6]
                self.next_look = 1200
            self.look[0] += (self.look_t[0] - self.look[0]) * 0.2
            self.look[1] += (self.look_t[1] - self.look[1]) * 0.2

    # ---- 渲染 ----
    def render(self) -> Image.Image:
        self.scr.clear()
        dy = int(math.sin(self.t * 0.0015) * 2.0) if self.breathe else 0
        frame = None
        fs = FRAME_SETS.get(self.expr)
        if fs is not None and fs.ok:
            tt = self.t - self.anim_t0
            frame = int(tt / fs.ms) % fs.count
        draw_face(self.scr, self.expr, self.open, dy,
                  int(self.look[0]), int(self.look[1]), frame)
        return apply_corner(self.scr.im)


# ---------------------------------------------------------------- 界面
class Studio:
    def __init__(self, root: tk.Tk, scale: int = 2):
        self.root = root
        self.scale = scale
        self.player = Player()
        self.photo = None
        self.thumbs: list[ImageTk.PhotoImage] = []
        self.buttons: dict[str, tk.Button] = {}
        self.last = time.perf_counter()
        self.fps_acc = 0.0
        self.fps_n = 0
        self.fps = 0.0

        self.current_key = "neutral"
        self.editor: tk.Toplevel | None = None
        self.editor_ui = None              # 内嵌的 anim_studio.Studio 实例
        self.link = DeviceLink()           # 设备串口联动（未连接时不发任何东西）

        root.title("ESP 表情动画测试台  ·  模拟设备屏幕（PC 复刻）")
        root.configure(bg="#12171b")
        root.protocol("WM_DELETE_WINDOW", self._on_close)

        reload_frames()

        self._build()
        self._bind_keys()
        self._select(self.player.expr)
        root.after(30, self._tick)

    # ---- 构建 ----
    def _build(self):
        top = tk.Frame(self.root, bg="#12171b")
        top.pack(padx=12, pady=(12, 6))

        sw, sh = W * self.scale, H * self.scale
        bezel = tk.Frame(top, bg="#000000", bd=0,
                         highlightthickness=3, highlightbackground="#2b333a")
        bezel.pack()
        self.screen_lbl = tk.Label(bezel, bg="#000000", bd=0)
        self.screen_lbl.pack(padx=8, pady=8)

        # 状态栏
        bar = tk.Frame(self.root, bg="#12171b")
        bar.pack(fill="x", padx=14, pady=(0, 4))

        self.lbl_now = tk.Label(bar, text="", bg="#12171b", fg="#7fe8dc",
                                font=("Microsoft YaHei UI", 11, "bold"))
        self.lbl_now.pack(side="left")

        self.lbl_fps = tk.Label(bar, text="", bg="#12171b", fg="#5c6b74",
                                font=("Consolas", 9))
        self.lbl_fps.pack(side="right")

        self.v_blink = tk.BooleanVar(value=True)
        self.v_breathe = tk.BooleanVar(value=True)
        self.v_wander = tk.BooleanVar(value=True)
        for text, var in (("自动眨眼", self.v_blink), ("呼吸浮动", self.v_breathe),
                          ("视线游移", self.v_wander)):
            cb = tk.Checkbutton(bar, text=text, variable=var, bg="#12171b",
                                fg="#9fb3bb", selectcolor="#12171b",
                                activebackground="#12171b", activeforeground="#7fe8dc",
                                bd=0, highlightthickness=0, command=self._sync_flags)
            cb.pack(side="right", padx=(10, 0))

        # 帧动画槽：给当前选中的表情做动画（内嵌 StartAnimStudio）
        slot = tk.Frame(self.root, bg="#12171b")
        slot.pack(fill="x", padx=14, pady=(2, 6))

        self.btn_edit = tk.Button(slot, text="✎  编辑当前表情的动画…",
                                  command=self._edit_current,
                                  bg="#0d3f3a", fg="#bff5ee", activebackground="#0f5a52",
                                  activeforeground="#ffffff", bd=0, padx=10, pady=4,
                                  font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2")
        self.btn_edit.pack(side="left")

        self.lbl_slot = tk.Label(slot, text="", bg="#12171b", fg="#6f8791",
                                 font=("Microsoft YaHei UI", 9))
        self.lbl_slot.pack(side="left", padx=(10, 0))

        # 对话触发词：给当前表情绑"大模型可以直接说的词"
        kw = tk.Frame(self.root, bg="#12171b")
        kw.pack(fill="x", padx=14, pady=(0, 8))

        tk.Label(kw, text="对话触发词", bg="#12171b", fg="#7fe8dc",
                 font=("Microsoft YaHei UI", 9, "bold")).pack(side="left")

        self.v_kw = tk.StringVar()
        self.ent_kw = tk.Entry(kw, textvariable=self.v_kw, width=34,
                               bg="#0b1114", fg="#bff5ee", insertbackground="#7fe8dc",
                               bd=0, highlightthickness=1,
                               highlightbackground="#2b333a", highlightcolor="#0d6b62",
                               font=("Microsoft YaHei UI", 9))
        self.ent_kw.pack(side="left", padx=(8, 6), ipady=3)
        self.ent_kw.bind("<Return>", lambda e: self._save_kw())

        self.btn_kw = tk.Button(kw, text="保存并生成表", command=self._save_kw,
                                bg="#0d3f3a", fg="#bff5ee", activebackground="#0f5a52",
                                activeforeground="#ffffff", bd=0, padx=10, pady=3,
                                font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2")
        self.btn_kw.pack(side="left")

        self.lbl_kw = tk.Label(kw, text="", bg="#12171b", fg="#6f8791",
                               font=("Microsoft YaHei UI", 9))
        self.lbl_kw.pack(side="left", padx=(10, 0))

        # 设备联动：点缩略图 → 设备屏幕同步换脸
        dev = tk.Frame(self.root, bg="#12171b")
        dev.pack(fill="x", padx=14, pady=(0, 8))

        tk.Label(dev, text="设备联动", bg="#12171b", fg="#7fe8dc",
                 font=("Microsoft YaHei UI", 9, "bold")).pack(side="left")

        self.v_port = tk.StringVar(value=load_device_port() or DeviceLink.autodetect())
        self.cmb_port = ttk.Combobox(dev, textvariable=self.v_port, width=9,
                                     values=DeviceLink.ports())
        self.cmb_port.pack(side="left", padx=(8, 4))

        self.btn_dev = tk.Button(dev, text="连接", command=self._toggle_dev,
                                 bg="#0d3f3a", fg="#bff5ee", activebackground="#0f5a52",
                                 activeforeground="#ffffff", bd=0, padx=10, pady=3,
                                 font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2")
        self.btn_dev.pack(side="left")

        self.v_follow = tk.BooleanVar(value=True)
        tk.Checkbutton(dev, text="跟随切换", variable=self.v_follow, bg="#12171b",
                       fg="#9fb3bb", selectcolor="#12171b", activebackground="#12171b",
                       activeforeground="#7fe8dc", bd=0, highlightthickness=0
                       ).pack(side="left", padx=(10, 0))

        self.lbl_dev = tk.Label(dev, text="未连接（点【连接】后，点缩略图设备就换脸）",
                                bg="#12171b", fg="#5c6b74",
                                font=("Microsoft YaHei UI", 9))
        self.lbl_dev.pack(side="left", padx=(10, 0))

        # 表情网格
        grid = tk.Frame(self.root, bg="#12171b")
        grid.pack(padx=10, pady=(4, 12))

        cols = 7
        for i, (key, cn) in enumerate(EXPRESSIONS):
            thumb = self._make_thumb(key)
            self.thumbs.append(thumb)
            b = tk.Button(grid, image=thumb, text=self._thumb_text(key), compound="top",
                          bg="#1a2126", fg="#9fb3bb", activebackground="#0d3f3a",
                          activeforeground="#ffffff", bd=0, highlightthickness=2,
                          highlightbackground="#1a2126", highlightcolor="#1a2126",
                          font=("Microsoft YaHei UI", 8), cursor="hand2",
                          command=lambda k=key: self._select(k))
            b.bind("<Double-Button-1>", lambda e, k=key: self._open_editor(k))
            b.grid(row=i // cols, column=i % cols, padx=3, pady=3, sticky="nsew")
            self.buttons[key] = b

        if not FRAME_SETS:
            note = tk.Label(self.root, bg="#12171b", fg="#5c6b74",
                            font=("Microsoft YaHei UI", 9),
                            text="还没有表情装帧动画（main/anim/ 为空，全部走几何绘制）")
            note.pack(pady=(0, 8))

    def _make_thumb(self, key: str) -> ImageTk.PhotoImage:
        scr = Screen()
        scr.clear()
        frame = 0 if is_anim(key) else None
        draw_face(scr, key, base_open(key), 0, 0, 0, frame)
        im = apply_corner(scr.im).resize((112, 60), Image.NEAREST)
        return ImageTk.PhotoImage(im)

    def _thumb_text(self, key: str) -> str:
        cn = dict(EXPRESSIONS)[key]
        return f"{cn}\n{key}" + ("  ● 帧动画" if is_anim(key) else "")

    def _bind_keys(self):
        keys = [k for k, _ in EXPRESSIONS]

        def typing() -> bool:
            """焦点在输入框里时别抢按键 —— 否则打个 COM3 就把表情切跑了。"""
            return isinstance(self.root.focus_get(), (tk.Entry, tk.Text))

        def step(delta):
            if typing():
                return
            i = keys.index(self.player.expr)
            self._select(keys[(i + delta) % len(keys)])

        self.root.bind("<Right>", lambda e: step(1))
        self.root.bind("<Left>", lambda e: step(-1))
        self.root.bind("<space>", lambda e: None if typing() else self.player.blink_once())
        for n in range(1, 10):
            self.root.bind(str(n),
                           lambda e, k=keys[n - 1]: None if typing() else self._select(k))

    def _sync_flags(self):
        self.player.auto_blink = self.v_blink.get()
        self.player.breathe = self.v_breathe.get()
        self.player.wander = self.v_wander.get()

    def _select(self, key: str):
        self.current_key = key
        self.player.set_expression(key)
        for k, b in self.buttons.items():
            b.configure(highlightbackground="#0d6b62" if k == key else "#1a2126",
                        bg="#0d3f3a" if k == key else "#1a2126")
        cn = dict(EXPRESSIONS)[key]
        self.lbl_now.configure(text=f"当前表情：{cn}  ({key})")
        self.btn_edit.configure(text=f"✎  编辑「{cn}」的动画…")
        self._update_slot_label()
        self._load_kw(key)
        self._push_face(key)          # 联动：设备屏幕跟着换

    # ---- 设备联动 ----

    def _toggle_dev(self):
        if self.link.is_open:
            self._disconnect_dev()
            return

        self.cmb_port.configure(values=DeviceLink.ports())   # 插拔后不用重启
        port = self.v_port.get().strip()
        if not port:
            messagebox.showinfo("设备联动", "先选一个串口（插上 USB 线后再点【连接】）。")
            return

        try:
            self.link.open(port)
        except ImportError:
            messagebox.showerror("缺少 pyserial",
                                 "设备联动要用 pyserial：\n\npip install pyserial")
            return
        except Exception as e:              # 常见：串口被串口监视器占用
            messagebox.showerror("打不开串口",
                                 f"{port}\n\n{e}\n\n"
                                 "串口很可能正被串口监视器占着 —— 先关掉它。")
            return

        save_device_port(port)
        self._refresh_dev_ui()
        # 连上先同步一次，省得"两边不一样"还要再点一下
        self._push_face(self.current_key)

    def _disconnect_dev(self):
        if self.link.is_open:
            self.link.send("face auto")     # 松开锁定，别让设备停在调试那张脸上
        self.link.close()
        self._refresh_dev_ui()

    def _refresh_dev_ui(self):
        if self.link.is_open:
            self.btn_dev.configure(text="断开")
            self.lbl_dev.configure(
                text=f"已连接 {self.link.port} · 点缩略图 → 设备 face <名字> hold",
                fg="#7fe8dc")
        else:
            self.btn_dev.configure(text="连接")
            self.lbl_dev.configure(text="未连接（点【连接】后，点缩略图设备就换脸）",
                                   fg="#5c6b74")

    def _push_face(self, key: str):
        """把选中的表情锁到设备上。没连串口时静默跳过（不影响纯 PC 预览）。"""
        if not self.link.is_open or not self.v_follow.get():
            return
        # hold = 锁定。默认的 `face <名字>` 只保持 6 秒，对照调表情根本不够用。
        if not self.link.send(f"face {key} hold"):
            self.lbl_dev.configure(text="串口写入失败 → 已断开", fg="#ff8a80")
            self.link.close()
            self._refresh_dev_ui()

    def _on_close(self):
        try:
            self._disconnect_dev()
        finally:
            self.root.destroy()

    # ---- 对话触发词 ----

    def _load_kw(self, key: str):
        """把当前表情的词填进输入框，并提示它会被模型怎么用。"""
        words = S.expr_keywords(key)
        self.v_kw.set("、".join(words))
        cn = dict(EXPRESSIONS)[key]
        if words:
            self.lbl_kw.configure(
                text=f"→ 模型写 [{words[0]}] 就等于 [{key}]；"
                     f"共 {len(words)} 个词，正文里会自然带上它",
                fg="#6f8791")
        else:
            self.lbl_kw.configure(
                text="→ 没绑词：这个表情只能由 ASCII 名字触发（模型不会主动用它）",
                fg="#5c6b74")

    def _save_kw(self):
        """保存当前表情的触发词，并重新生成 main/expr_keywords.h。"""
        key = self.current_key
        raw = self.v_kw.get()
        words = [w.strip() for w in re.split(r"[,，、;；\s]+", raw) if w.strip()]

        # 去重但保持顺序（模型看到重复词只会更糊涂）
        seen, uniq = set(), []
        for w in words:
            if w not in seen:
                seen.add(w)
                uniq.append(w)

        allkw = S.load_keywords()
        allkw[key] = uniq
        try:
            S.save_keywords(allkw)
            summary = S.rebuild_keywords(allkw)
        except Exception as e:              # pragma: no cover
            messagebox.showerror("保存失败", str(e))
            return

        self._load_kw(key)
        cn = dict(EXPRESSIONS)[key]
        messagebox.showinfo(
            "已保存",
            f"「{cn}」的触发词：{'、'.join(uniq) if uniq else '（清空）'}\n\n"
            f"{summary}\n\n"
            "★ 要生效需要重新编译烧录：设备把这份词表编进固件，"
            "同时写进发给大模型的提示词。\n"
            "   idf.py build flash\n\n"
            "之后模型就会用这些词指定表情，例如：\n"
            "   [neutral|哇]哇，这也太厉害了吧 → 星星眼")

    def _update_slot_label(self):
        keys = sorted(FRAME_SETS, key=lambda k: EXPR_KEYS.index(k))
        if not keys:
            self.lbl_slot.configure(
                text="已装帧动画：无（全部表情走几何绘制）", fg="#6f8791")
            return
        names = "、".join(S.expr_cn(k) for k in keys)
        kb = S.anim_installed_kb()
        txt = f"已装帧动画 {len(keys)} 个：{names} · 合计 {kb:.0f} KB"
        if self.current_key in FRAME_SETS:
            fs = FRAME_SETS[self.current_key]
            txt += (f"　|　当前表情：{fs.count} 帧 / {fs.ms} ms"
                    f" · {fs.w}x{fs.h}")
        self.lbl_slot.configure(text=txt, fg="#6f8791")

    # ---- 内嵌 StartAnimStudio：选中的表情 ↔ 正在编辑的动画 ----

    def _edit_current(self):
        self._open_editor(self.current_key)

    def _open_editor(self, key: str):
        """为某个表情打开动画编辑器（同一个进程里的子窗口，双击缩略图也可以）。"""
        if self.editor is not None and self.editor.winfo_exists():
            if getattr(self.editor_ui, "expr_key", None) == key:
                self.editor.lift()
                self.editor.focus_force()
                return
            self.editor.destroy()          # 换表情：编辑器重开，现场从会话记忆恢复
        self.editor = None
        self.editor_ui = None

        try:
            import anim_studio
        except Exception as e:             # pragma: no cover
            messagebox.showerror("打不开编辑器",
                                 f"加载 tools/anim_studio.py 失败：\n{e}")
            return

        win = tk.Toplevel(self.root)
        self.editor = win
        try:
            self.editor_ui = anim_studio.Studio(
                win, expr_key=key,
                session=S.load_sessions().get(key),
                on_deployed=self._on_anim_deployed,
                on_close=self._forget_editor)
        except Exception as e:             # pragma: no cover
            win.destroy()
            self.editor = self.editor_ui = None
            messagebox.showerror("打不开编辑器", str(e))
            return
        win.transient(self.root)

    def _forget_editor(self):
        self.editor = None
        self.editor_ui = None

    def _on_anim_deployed(self, key: str):
        """编辑器装好帧数据后：立刻重读 main/anim/ → 重做缩略图 → 播新表情。"""
        reload_frames()
        self._rebuild_thumbs()
        if self.player.expr == key and not self.player.transition:
            self.player.anim_t0 = self.player.t      # 同表情：从第 0 帧重播
        self._select(key)

    def _rebuild_thumbs(self):
        self.thumbs.clear()
        for key, _ in EXPRESSIONS:
            thumb = self._make_thumb(key)
            self.thumbs.append(thumb)
            b = self.buttons.get(key)
            if b is not None:
                b.configure(image=thumb, text=self._thumb_text(key))

    # ---- 主循环 ----
    def _tick(self):
        now = time.perf_counter()
        dt = (now - self.last) * 1000.0
        self.last = now
        if dt > 200:
            dt = 200.0

        self.player.update(dt)
        im = self.player.render()
        if self.scale != 1:
            im = im.resize((W * self.scale, H * self.scale), Image.NEAREST)
        self.photo = ImageTk.PhotoImage(im)
        self.screen_lbl.configure(image=self.photo)

        self.fps_acc += dt
        self.fps_n += 1
        if self.fps_acc >= 500:
            self.fps = self.fps_n * 1000.0 / self.fps_acc
            self.fps_acc = 0.0
            self.fps_n = 0
            self.lbl_fps.configure(text=f"{self.fps:.0f} fps")

        self.root.after(30, self._tick)


def main() -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    scale = 2
    for a in sys.argv[1:]:
        if a.startswith("--scale="):
            scale = max(1, min(4, int(a.split("=", 1)[1])))

    root = tk.Tk()
    Studio(root, scale)
    if "--selftest" in sys.argv:
        root.after(600, root.destroy)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
