#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
anim2frames.py —— 表情动画调试台

把任意动画（mp4 / mov / gif / webp / PNG 序列）压成【设备能直接贴屏】的帧数据：

    动画文件 --ffmpeg抽帧+缩放--> RGBA 帧 --4色量化--> 索引图 --2bpp打包--> frames.h

产物（默认写到 tools/out/<name>/）：
    png/frame_0000.png ...   已量化的逐帧图，肉眼核对减色效果
    sheet.png                拼图预览，一眼看完整个动画
    preview.gif              回放预览（就是设备上会看到的样子）
    frames.h                 直接 #include 进固件的 const 数组
    report.txt               预算报告（flash 占用 / SPI 耗时 / 帧率余量）

用法示例
--------
    # 没有任何素材时，先用内置示例确认工具链本身是通的
    python tools/anim2frames.py --demo

    # 转自己的动画：320x170、15fps、2bpp
    python tools/anim2frames.py my_sparkle.mp4 --name sparkle

    # 只算预算，不写任何文件
    python tools/anim2frames.py my_sparkle.mp4 --dry-run

    # 动画只有一小块在动，自动裁掉四周空白（默认开启）能省一大半 flash
    python tools/anim2frames.py my_sparkle.gif --trim --trim-pad 2

设计要点（为什么这样最省）
--------------------------
* 帧数据放在 flash 的 .rodata（const 数组），【不占 RAM】；运行时只要一条行缓冲。
* 只用 4 色调色板（BG/MAIN/GLOW/WHITE），天然适配单色霓虹主题，2bpp 打包。
* 不引入任何运行时解码器（PNG/JPEG/GIF），设备端只做"查表 + memcpy"。
* 时间轴/缩放仍归代码管：帧序列只存"形状"，想做呼吸脉动可以少出几帧循环播。
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageSequence

# ---------------------------------------------------------------- 常量 / 默认值

# 与 main/face.c 的主题色一一对应：BG / MAIN / GLOW / WHITE
# ★2026-11-01：face.c 已改成"亮白主体 + 中性暗灰光晕"，这里同步：
#     default = 跟随固件（白），white = 纯白高对比，cyan = 旧的蓝绿主题（保留备用）
PALETTE_THEMES = {
    "default": ["04080C", "EBFAFA", "262A2E", "EBFAFA"],  # = COL_BG / COL_MAIN / COL_GLOW / COL_WHITE
    "white":   ["000000", "FFFFFF", "3A3A3A", "FFFFFF"],  # 纯白，黑底更干净
    "cyan":    ["04080C", "00EBD2", "00423A", "EBFAFA"],  # 旧蓝绿（青色霓虹）
}
DEFAULT_THEME = "default"
DEFAULT_PALETTE = PALETTE_THEMES[DEFAULT_THEME]
PAL_NAMES = ["BG", "MAIN", "GLOW", "WHITE"]

# 设备侧参数（只用于报告估算）
DEFAULT_SPI_HZ = 40_000_000
DEFAULT_FLASH_BUDGET_KB = 4992          # anim 分区 4.875MB（帧数据已不占 app）

VIDEO_EXT = {".mp4", ".mov", ".webm", ".mkv", ".avi", ".m4v"}
ANIM_EXT = {".gif", ".webp", ".apng"}
IMG_EXT = {".png", ".jpg", ".jpeg", ".bmp"}


# ---------------------------------------------------------------- 小工具

def rgb565(r: int, g: int, b: int) -> int:
    """与 components/panel/include/st7789.h 的 st7789_rgb565() 完全一致。"""
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


def hex_to_rgb(s: str) -> tuple[int, int, int]:
    s = s.strip().lstrip("#")
    if len(s) == 3:
        s = "".join(c * 2 for c in s)
    if len(s) != 6:
        raise ValueError(f"颜色格式不对：{s!r}（应为 6 位十六进制，如 00EBD2）")
    return int(s[0:2], 16), int(s[2:4], 16), int(s[4:6], 16)


def parse_size(s: str) -> tuple[int, int]:
    m = s.lower().replace("×", "x").split("x")
    if len(m) != 2:
        raise ValueError(f"尺寸格式不对：{s!r}（应形如 320x170）")
    return int(m[0]), int(m[1])


def human(n: float) -> str:
    if n < 1024:
        return f"{n:.0f} B"
    if n < 1024 * 1024:
        return f"{n / 1024:.1f} KB"
    return f"{n / 1024 / 1024:.2f} MB"


def read_exact(fp, n: int) -> bytes | None:
    """从管道读满 n 字节；流结束返回 None。ffmpeg 的 read() 可能返回不足量。"""
    buf = bytearray()
    while len(buf) < n:
        chunk = fp.read(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return bytes(buf)


# ---------------------------------------------------------------- 帧源

class Cfg:
    pass


def probe_size(path: Path, rotate: int = 0) -> tuple[int, int]:
    """用 ffprobe 问出视频原始宽高（旋转 90/270 时宽高互换）。"""
    cmd = ["ffprobe", "-v", "error", "-select_streams", "v:0",
           "-show_entries", "stream=width,height", "-of", "csv=p=0:s=x", str(path)]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=30).stdout.strip()
        w, h = (int(v) for v in out.split("x")[:2])
    except Exception as e:
        raise SystemExit(f"读不到视频尺寸（需要 ffprobe）：{e}") from e
    if rotate in (90, 270):
        w, h = h, w
    return w, h


def iter_video(path: Path, cfg: Cfg):
    """mp4/mov/webm…：ffmpeg 只负责抽帧和旋转，输出【原始尺寸】的 RGBA 裸流。

    ★为什么不在 ffmpeg 里做 scale/pad：画布要能像 PS 一样自由缩放和平移，
      交给 ffmpeg 的 scale+pad 表达不了"内容偏到画布外"这种效果。
      统一用 compose_canvas() 在 Python 里摆位，预览和出帧才是同一套代码。
    """
    vf = [f"fps={cfg.fps:g}"]
    if cfg.rotate:
        vf.append({90: "transpose=1", 180: "transpose=2", 270: "transpose=3"}[cfg.rotate])
    vf.append("format=rgba")

    w, h = probe_size(path, cfg.rotate)

    cmd = ["ffmpeg", "-nostdin", "-v", "error"]
    if cfg.start > 0:
        cmd += ["-ss", f"{cfg.start:g}"]
    if cfg.end:
        cmd += ["-t", f"{cfg.end - cfg.start:g}"]
    cmd += ["-i", str(path), "-vf", ",".join(vf), "-f", "rawvideo",
            "-pix_fmt", "rgba", "-"]

    frame_bytes = w * h * 4
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            bufsize=frame_bytes * 4)
    try:
        while True:
            buf = read_exact(proc.stdout, frame_bytes)
            if buf is None:
                break
            yield Image.frombytes("RGBA", (w, h), buf)
    finally:
        proc.stdout.close()
        err = proc.stderr.read().decode("utf-8", "replace").strip()
        proc.stderr.close()
        proc.wait()
        if proc.returncode not in (0, None) and err:
            print(f"[ffmpeg] {err}", file=sys.stderr)


def prepare(im: Image.Image, cfg: Cfg) -> Image.Image:
    """只做旋转与格式统一；适配画布交给 compose_canvas()。"""
    im = im.convert("RGBA")
    if cfg.rotate:
        im = im.rotate(-cfg.rotate, expand=True)  # rotate 正值=逆时针，对齐 transpose
    return im


def content_rect(im: Image.Image, cfg: Cfg) -> tuple[int, int, int, int]:
    """内容缩放后在画布上的位置 (x, y, w, h)，可超出画布边界。"""
    w, h = cfg.size
    iw, ih = im.size

    if cfg.fit == "stretch":
        base_w, base_h = float(w), float(h)
    else:
        s = (max if cfg.fit == "cover" else min)(w / iw, h / ih)
        base_w, base_h = iw * s, ih * s

    nw = max(1, round(base_w * cfg.zoom))
    nh = max(1, round(base_h * cfg.zoom))
    x = (w - nw) // 2 + cfg.pan_x
    y = (h - nh) // 2 + cfg.pan_y
    return x, y, nw, nh


def compose_canvas(im: Image.Image, cfg: Cfg) -> Image.Image:
    """把一帧原始画面摆到 w×h 画布上（PS 画布语义）：

       等比适配(fit) → 乘 zoom → 加 pan 偏移 → 超出裁剪、不足补黑
    """
    w, h = cfg.size

    if im.mode == "RGBA":
        bg = Image.new("RGBA", im.size, (0, 0, 0, 255))
        im = Image.alpha_composite(bg, im).convert("RGB")
    else:
        im = im.convert("RGB")

    x, y, nw, nh = content_rect(im, cfg)
    scaled = im.resize((nw, nh), Image.LANCZOS)

    canvas = Image.new("RGB", (w, h), (0, 0, 0))
    canvas.paste(scaled, (x, y))     # 负坐标/超出部分由 PIL 自动裁掉
    return canvas


def resample_by_time(frames, durations, cfg: Cfg):
    """按时间轴重采样到目标 fps（GIF/PNG 序列的帧间隔通常不是等距的）。"""
    t = 0.0
    spans = []
    for im, d in zip(frames, durations):
        spans.append((t, t + d, im))
        t += d
    if t <= 0:
        return []

    t0 = cfg.start * 1000.0
    t1 = min(cfg.end * 1000.0, t) if cfg.end else t
    step = 1000.0 / cfg.fps

    out = []
    tt = t0
    idx = 0
    while tt < t1 - 1e-6:
        if cfg.max_frames and len(out) >= cfg.max_frames:
            break
        while idx + 1 < len(spans) and tt >= spans[idx][1]:
            idx += 1
        out.append(spans[idx][2])
        tt += step
    return out


def iter_anim_image(path: Path, cfg: Cfg):
    """gif / webp（多帧）与单帧图片。"""
    im = Image.open(path)
    n = getattr(im, "n_frames", 1)
    if n <= 1:
        yield prepare(im, cfg)
        return

    raw, durs = [], []
    for page in ImageSequence.Iterator(im):
        raw.append(page.convert("RGBA"))
        durs.append(max(10, page.info.get("duration", 40)))

    for f in resample_by_time(raw, durs, cfg):
        yield prepare(f, cfg)


def iter_dir_frames(path: Path, cfg: Cfg):
    """目录：按文件名排序当成序列帧，帧长取 1/--src-fps。"""
    files = sorted(p for p in path.iterdir() if p.suffix.lower() in IMG_EXT | ANIM_EXT)
    if not files:
        raise SystemExit(f"目录里没有图片/动画：{path}")

    dur = 1000.0 / max(1.0, cfg.src_fps)
    raw = [Image.open(p).convert("RGBA") for p in files]
    for f in resample_by_time(raw, [dur] * len(raw), cfg):
        yield prepare(f, cfg)


def load_raw_frames(path: Path, cfg: Cfg):
    """按扩展名分派，返回【原始尺寸】的 RGBA 帧列表（还没适配画布）。"""
    if path.is_dir():
        return list(iter_dir_frames(path, cfg))

    ext = path.suffix.lower()
    if ext in VIDEO_EXT:
        if not shutil.which("ffmpeg"):
            raise SystemExit("找不到 ffmpeg：请先安装并加入 PATH（或改用 GIF/PNG 序列）")
        return list(iter_video(path, cfg))
    if ext in ANIM_EXT or ext in IMG_EXT:
        return list(iter_anim_image(path, cfg))
    raise SystemExit(f"不支持的格式：{ext}（支持 "
                     f"{' '.join(sorted(VIDEO_EXT | ANIM_EXT | IMG_EXT))} 或目录）")


# ---------------------------------------------------------------- 内置示例动画

def draw_star(d: ImageDraw.ImageDraw, cx: float, cy: float, R: float,
              rin_ratio: float, color, k: float = 3.0, n: int = 64):
    """凹边四角星：r(θ) = rin + (R-rin)·|cos2θ|^k。
    k 越大四条边凹得越狠，尖角越细长（1.7 会胖成"十"字，3.0 才像星星）。"""
    rin = R * rin_ratio
    pts = []
    for i in range(n):
        a = 2 * math.pi * i / n
        r = rin + (R - rin) * abs(math.cos(2 * a)) ** k
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    d.polygon(pts, fill=color)


def draw_capsule(base: Image.Image, cx: float, cy: float, w: int, h: int,
                 deg: float, color):
    """倾斜圆角胶囊：先画轴对齐圆角矩形，再旋转贴回去。"""
    pad = int(max(w, h)) + 4
    layer = Image.new("RGBA", (pad, pad), (0, 0, 0, 0))
    ImageDraw.Draw(layer).rounded_rectangle(
        ((pad - w) / 2, (pad - h) / 2, (pad + w) / 2, (pad + h) / 2),
        radius=h / 2, fill=color)
    layer = layer.rotate(deg, resample=Image.BICUBIC, center=(pad / 2, pad / 2))
    base.alpha_composite(layer, (int(cx - pad / 2), int(cy - pad / 2)))


def iter_demo_frames(cfg: Cfg):
    """3.6 秒示例：4 档颜色各司其职 ——
       BG 背景 / GLOW 暗青光晕 / MAIN 青色主体 / WHITE 白色高光，
       跑一遍就能看出量化后每一档实际长什么样。"""
    w, h = cfg.size
    bg = tuple(hex_to_rgb(cfg.palette[0])) + (255,)
    main = tuple(hex_to_rgb(cfg.palette[1])) + (255,)
    glow = tuple(hex_to_rgb(cfg.palette[2])) + (255,)
    hi = tuple(hex_to_rgb(cfg.palette[3])) + (255,)

    t_end = cfg.end if cfg.end else 3.6
    n = int(max(0.0, t_end - cfg.start) * cfg.fps)
    cx, cy = w / 2, h * 0.40

    for i in range(n):
        if cfg.max_frames and i >= cfg.max_frames:
            break
        t = cfg.start + i / cfg.fps
        im = Image.new("RGBA", (w, h), bg)
        d = ImageDraw.Draw(im)

        # 眼睛：左 "/"、右 "\"，组成"八"字；高度随呼吸开合
        open_ = 0.80 + 0.20 * math.sin(t * 2 * math.pi / 2.0)
        eh = max(8, int(20 * open_))
        for sgn in (-1, 1):
            ex = cx + sgn * w * 0.115
            draw_capsule(im, ex, cy - 26, 50, eh + 6, sgn * 25, glow)   # 光晕
            draw_capsule(im, ex, cy - 26, 44, eh, sgn * 25, main)       # 主体

        # 嘴：倒三角（外面先罩一层放大 3px 的光晕）
        mw, mh, my = 30, 24, h * 0.76
        d.polygon([(cx - mw / 2 - 3, my - 3), (cx + mw / 2 + 3, my - 3),
                   (cx, my + mh + 3)], fill=glow)
        d.polygon([(cx - mw / 2, my), (cx + mw / 2, my), (cx, my + mh)], fill=main)

        # 星星：暗色底衬 + 白色主体，验证 GLOW / WHITE 两档
        R = 22 + 8 * math.sin(t * 2 * math.pi / 1.6)
        by = cy + h * 0.16
        sr = 10 * max(0.0, math.sin(t * 2 * math.pi / 1.8))
        for bx in (cx - w * 0.21, cx + w * 0.21):
            draw_star(d, bx, by, R + 3, 0.16, glow)
            draw_star(d, bx, by, R, 0.16, hi)
            if sr > 1:
                for dx, dy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
                    draw_star(d, bx + dx * (R + sr + 8) * 0.70,
                              by + dy * (R + sr + 8) * 0.70, sr, 0.16, hi)

        yield im


# ---------------------------------------------------------------- 量化 / 打包

def flatten_rgba(im: Image.Image, bg_rgb) -> np.ndarray:
    """RGBA → RGB。透明像素直接落到 BG，半透明按 BG 合成，避免出现"空洞"。"""
    a = np.asarray(im.convert("RGBA"), dtype=np.uint16)
    rgb = a[..., :3]
    alpha = a[..., 3:4].astype(np.uint32)
    bg = np.array(bg_rgb, dtype=np.uint32)
    out = (rgb * alpha + bg * (255 - alpha) + 127) // 255
    return out.astype(np.uint8)


def quantize(rgb: np.ndarray, pal_rgb: np.ndarray, cfg: Cfg) -> np.ndarray:
    """3 通道图 → 索引图（0..3）。luma 分档适合霓虹单色，nearest 保留原色相近度。"""
    if cfg.quant == "nearest":
        diff = rgb.astype(np.int32)[:, :, None, :] - pal_rgb[None, None, :, :].astype(np.int32)
        dist = (diff * diff).sum(axis=3)
        return dist.argmin(axis=2).astype(np.uint8)

    # 亮度分档：暗→BG，中暗→GLOW，中亮→MAIN，很亮→WHITE
    l = (0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2])
    idx = np.zeros(l.shape, dtype=np.uint8)
    idx[l >= cfg.th_bg] = 2      # 先是光晕档
    idx[l >= cfg.th_glow] = 1    # 再抬到主体色
    idx[l >= cfg.th_white] = 3   # 高光
    return idx


def union_bbox(idxs: list[np.ndarray], pad: int, shape,
               min_px: int = 2) -> tuple[int, int, int, int]:
    """整段动画的并集包围盒 —— 逐帧单独裁会导致帧尺寸不一致，打包就没法定长索引。

    min_px：一行/一列的非背景像素少于这个数就当作噪声不计入。
    视频压缩在纯黑背景上会产生零散亮斑，不滤掉的话包围盒会被撑到整屏，
    flash 直接翻倍（实测 h264 素材能多出 25% 宽）。"""
    mask = np.zeros(shape, dtype=bool)
    for a in idxs:
        mask |= (a != 0)
    if min_px > 1:
        rows = mask.sum(axis=1) >= min_px
        cols = mask.sum(axis=0) >= min_px
        mask &= rows[:, None] & cols[None, :]

    ys, xs = np.where(mask)
    if len(ys) == 0:
        return 0, 0, shape[1], shape[0]
    x0 = max(0, int(xs.min()) - pad)
    y0 = max(0, int(ys.min()) - pad)
    x1 = min(shape[1] - 1, int(xs.max()) + pad)
    y1 = min(shape[0] - 1, int(ys.max()) + pad)
    return x0, y0, x1, y1


def pack_2bpp(idx: np.ndarray) -> bytes:
    """每字节 4 像素，高 2 位是最左像素（与 gfx_blit_2bpp 约定一致）。"""
    h, w = idx.shape
    stride = (w + 3) // 4
    a = np.pad(idx, ((0, 0), (0, stride * 4 - w)), constant_values=0).astype(np.uint16)
    a = a.reshape(h, stride, 4)
    b = (a[:, :, 0] << 6) | (a[:, :, 1] << 4) | (a[:, :, 2] << 2) | a[:, :, 3]
    return b.astype(np.uint8).tobytes()


def pack_1bpp(idx: np.ndarray) -> bytes:
    """每字节 8 像素，MSB 在最左；索引 >=1 一律视为"亮"。"""
    h, w = idx.shape
    stride = (w + 7) // 8
    a = np.pad((idx != 0), ((0, 0), (0, stride * 8 - w)), constant_values=False)
    return np.packbits(a.reshape(h, -1), axis=1).tobytes()


# ---------------------------------------------------------------- 输出

def idx_to_image(idx: np.ndarray, pal_rgb: np.ndarray) -> Image.Image:
    return Image.fromarray(pal_rgb[idx], "RGB")


def write_pngs(outdir: Path, idxs: list[np.ndarray], pal_rgb: np.ndarray):
    d = outdir / "png"
    d.mkdir(parents=True, exist_ok=True)
    for i, a in enumerate(idxs):
        idx_to_image(a, pal_rgb).save(d / f"frame_{i:04d}.png")


def write_sheet(outdir: Path, idxs: list[np.ndarray], pal_rgb: np.ndarray, cols: int):
    if cols <= 0 or not idxs:
        return
    th, tw = idxs[0].shape
    rows = (len(idxs) + cols - 1) // cols
    pad, gap = 4, 2
    W = cols * tw + (cols + 1) * gap
    H = rows * th + (rows + 1) * gap
    sheet = Image.new("RGB", (W, H), (24, 24, 24))
    for i, a in enumerate(idxs):
        r, c = divmod(i, cols)
        sheet.paste(idx_to_image(a, pal_rgb),
                    (gap + c * (tw + gap), gap + r * (th + gap)))
    sheet.save(outdir / "sheet.png")


def write_gif(outdir: Path, idxs: list[np.ndarray], pal_rgb: np.ndarray, fps: float):
    if not idxs:
        return
    flat = np.zeros((256, 3), dtype=np.uint8)
    flat[:len(pal_rgb)] = pal_rgb
    frames = []
    for a in idxs:
        im = Image.fromarray(a, "P")
        im.putpalette(flat.flatten().tolist())
        frames.append(im)
    frames[0].save(outdir / "preview.gif", save_all=True,
                   append_images=frames[1:], duration=max(10, int(1000 / fps)),
                   loop=0, disposal=2, optimize=False)


def write_header(outdir: Path, name: str, idxs: list[np.ndarray],
                 pal_rgb: np.ndarray, cfg: Cfg, src: str, crop) -> Path:
    h, w = idxs[0].shape
    bpp = cfg.bpp
    stride = (w + 3) // 4 if bpp == 2 else (w + 7) // 8
    frame_bytes = stride * h
    pk = pack_2bpp if bpp == 2 else pack_1bpp
    blobs = [pk(a) for a in idxs]
    assert all(len(b) == frame_bytes for b in blobs)

    up = name.upper()
    lines = []
    w_add = lines.append
    w_add("/*")
    w_add(" * 由 tools/anim2frames.py 生成，请勿手改。")
    w_add(f" * 源      : {src}")
    w_add(f" * 区域    : {w} x {h}  (原 {cfg.size[0]}x{cfg.size[1]}，裁剪 x={crop[0]} y={crop[1]})")
    w_add(f" * 帧数    : {len(blobs)}")
    w_add(f" * 帧间隔  : {1000.0 / cfg.fps:.1f} ms  ({cfg.fps:g} fps)")
    if bpp == 2:
        w_add(" * 位深    : 2 bpp，每字节 4 像素，高 2 位 = 最左像素")
    else:
        w_add(" * 位深    : 1 bpp，每字节 8 像素，MSB = 最左像素（索引>=1 视为亮）")
    w_add(" * 调色板  : 0=BG(不绘制) 1=MAIN 2=GLOW 3=WHITE")
    w_add(" * 注意    : 数组是 static const，只在一个 .c 里 include ——")
    w_add(" *           多个 .c 包含会让这份数据在 flash 里存多份。")
    w_add(f" * 占用    : {human(frame_bytes)}/帧，合计 {human(frame_bytes * len(blobs))}（flash .rodata）")
    w_add(" *")
    w_add(" * 设备侧用法：")
    w_add(f" *   gfx_blit_{'2' if bpp == 2 else '1'}bpp(x, y, {up}_W, {up}_H,")
    w_add(f" *                {name}_frames[frame_index], {name}_pal);")
    w_add(" */")
    w_add("#pragma once")
    w_add("#include <stdint.h>")
    w_add("")
    w_add(f"#define {up}_W            {w}")
    w_add(f"#define {up}_H            {h}")
    w_add(f"#define {up}_X            {crop[0]}      /* 画布内左上角，blit 直接用 */")
    w_add(f"#define {up}_Y            {crop[1]}")
    w_add(f"#define {up}_STRIDE       {stride}")
    w_add(f"#define {up}_BPP          {bpp}")
    w_add(f"#define {up}_FRAME_BYTES  {frame_bytes}")
    w_add(f"#define {up}_FRAME_COUNT  {len(blobs)}")
    w_add(f"#define {up}_FRAME_MS     {int(round(1000.0 / cfg.fps))}")
    w_add("")
    w_add("/* RGB565 调色板（与 st7789_rgb565() 同值，可直接喂 gfx） */")
    w_add(f"static const uint16_t {name}_pal[4] = {{")
    for i, c in enumerate(pal_rgb):
        r, g, b = int(c[0]), int(c[1]), int(c[2])
        w_add(f"    0x{rgb565(r, g, b):04X},   /* {i} {PAL_NAMES[i]}  #{r:02X}{g:02X}{b:02X} */")
    w_add("};")
    w_add("")
    w_add(f"static const uint8_t {name}_frames[{up}_FRAME_COUNT][{up}_FRAME_BYTES]")
    w_add("    __attribute__((aligned(4))) = {")
    for fi, blob in enumerate(blobs):
        w_add(f"    {{   /* frame {fi} */")
        for off in range(0, len(blob), 16):
            chunk = blob[off:off + 16]
            w_add("        " + " ".join(f"0x{b:02X}," for b in chunk))
        w_add("    },")
    w_add("};")
    w_add("")

    path = outdir / "frames.h"
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def build_report(cfg: Cfg, src: str, crop, shape, n_frames: int, frame_bytes: int,
                 hist=None) -> str:
    w, h = shape[1], shape[0]
    full_w, full_h = cfg.size
    total = frame_bytes * n_frames

    spi_full = full_w * full_h * 2 * 8 / cfg.spi_hz * 1000.0      # ms
    spi_region = w * h * 2 * 8 / cfg.spi_hz * 1000.0
    budget = cfg.flash_budget * 1024
    frame_ms = 1000.0 / cfg.fps

    L = []
    a = L.append
    a("=" * 62)
    a("  表情动画预算报告")
    a("=" * 62)
    a(f"  源            : {src}")
    a(f"  输出区域      : {w} x {h}  (画布 {full_w}x{full_h}，裁剪左{crop[0]} 上{crop[1]})")
    a(f"  帧数 / 帧率   : {n_frames} 帧 @ {cfg.fps:g} fps（{frame_ms:.1f} ms/帧）")
    if cfg.start_frame or cfg.end_frame >= 0:
        end = cfg.end_frame if cfg.end_frame >= 0 else (cfg.start_frame + n_frames - 1)
        a(f"  帧范围        : {cfg.start_frame} .. {end}（含两端）")
    a(f"  画布摆位      : fit={cfg.fit}  zoom={cfg.zoom:.3g}  "
      f"pan=({cfg.pan_x:+d},{cfg.pan_y:+d})")
    a(f"  位深          : {cfg.bpp} bpp")
    a(f"  配色          : {cfg.theme}  "
      + ",".join("#" + c.upper() for c in cfg.palette))
    if hist is not None:
        if cfg.bpp == 1:
            a(f"  色阶占比      : BG {hist[0]:.1f}%  亮 {100 - hist[0]:.1f}%"
              "（1bpp 只有亮/暗，GLOW 与 WHITE 会被抹平）")
        else:
            a("  色阶占比      : " + "  ".join(
                f"{PAL_NAMES[i]} {hist[i]:.1f}%" for i in range(4)))
    a("")
    a(f"  每帧数据      : {human(frame_bytes)}（{frame_bytes} B）")
    a(f"  flash 合计    : {human(total)}   (anim 分区 {cfg.flash_budget} KB 的 {total / budget * 100:.1f}%)")
    a(f"  运行时 RAM    : {human(full_w * 2)} 行缓冲（1 行 RGB565）+ 16 B 状态")
    a("")
    a(f"  SPI 40MHz 全屏 : {spi_full:.1f} ms/帧 → 上限 {1000.0 / spi_full:.0f} fps")
    a(f"  SPI 40MHz 区域 : {spi_region:.1f} ms/帧（只刷这块）")
    a(f"  一帧预算       : {frame_ms:.1f} ms，SPI 占 {spi_full / frame_ms * 100:.0f}%"
      f"（全屏）/ {spi_region / frame_ms * 100:.0f}%（局部）")
    if total > budget * 0.5:
        a("  [!] 超过分区一半，建议降帧率 / 缩区域 / 减少帧数")
    elif total > budget * 0.25:
        a("  [!] 占分区 25% 以上，注意和语音模型的余量")
    else:
        a("  [OK] 余量充足")
    a("=" * 62)
    return "\n".join(L)


# ---------------------------------------------------------------- 主流程

def build_cfg(argv=None) -> Cfg:
    p = argparse.ArgumentParser(
        description="表情动画调试台：动画 → PNG 序列 + 2bpp 打包 frames.h",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="先用 --demo 验证工具链，再用自己的动画文件。")

    p.add_argument("input", nargs="?", help="动画文件 / PNG图 / 目录；配合 --demo 时省略")
    p.add_argument("--demo", action="store_true", help="用内置生成的示例动画跑完整流程")

    p.add_argument("--size", default="320x170", help="输出画布尺寸，默认 320x170（横屏）")
    p.add_argument("--fit", default="contain", choices=["contain", "cover", "stretch"],
                   help="缩放方式：contain 补黑边 / cover 裁满 / stretch 拉伸")
    p.add_argument("--fps", type=float, default=15.0, help="抽帧帧率，默认 15")
    p.add_argument("--src-fps", type=float, default=25.0, help="目录序列的原始帧率，默认 25")
    p.add_argument("--start", type=float, default=0.0, help="起始时间（秒）")
    p.add_argument("--end", type=float, default=None, help="结束时间（秒）")
    p.add_argument("--max-frames", type=int, default=0, help="最多取多少帧，0=不限")
    p.add_argument("--rotate", type=int, default=0, choices=[0, 90, 180, 270],
                   help="先旋转再缩放")

    # ---- 画布摆位（像 PS 一样把素材放进画布） ----
    p.add_argument("--zoom", type=float, default=1.0,
                   help="在 --fit 基础上再缩放，1.0 = 刚好装进画布")
    p.add_argument("--pan-x", type=int, default=0, help="内容向右平移的像素（可为负）")
    p.add_argument("--pan-y", type=int, default=0, help="内容向下平移的像素（可为负）")
    p.add_argument("--start-frame", type=int, default=0,
                   help="从抽帧后的第几帧开始（0 起）")
    p.add_argument("--end-frame", type=int, default=-1,
                   help="到第几帧结束（含），-1 = 到末尾")

    p.add_argument("--bpp", type=int, default=2, choices=[1, 2], help="位深，默认 2")
    p.add_argument("--quant", default="luma", choices=["luma", "nearest"],
                   help="量化方式：luma 亮度分档（推荐霓虹风）/ nearest RGB 最近邻")
    p.add_argument("--th-bg", type=float, default=24.0, help="亮度低于此 → BG，默认 24")
    p.add_argument("--th-glow", type=float, default=90.0, help="亮度低于此 → GLOW，默认 90")
    p.add_argument("--th-white", type=float, default=238.0, help="亮度高于此 → WHITE，默认 238")
    p.add_argument("--theme", default=DEFAULT_THEME, choices=sorted(PALETTE_THEMES),
                   help="配色主题：default=跟随 face.c（白主体）、white=纯白、cyan=旧蓝绿")
    p.add_argument("--palette", default=None,
                   help="直接指定 4 色调色板 BG,MAIN,GLOW,WHITE（十六进制）；"
                        "给了它就覆盖 --theme")

    p.add_argument("--trim", dest="trim", action="store_true", default=True,
                   help="裁掉四周空白（默认开，省 flash）")
    p.add_argument("--no-trim", dest="trim", action="store_false", help="不裁剪")
    p.add_argument("--trim-pad", type=int, default=1, help="裁剪后四周留白像素，默认 1")
    p.add_argument("--trim-min", type=int, default=2,
                   help="一行/列至少多少非背景像素才算内容（滤掉视频压缩噪点），默认 2")

    p.add_argument("--name", default="anim", help="C 符号前缀，默认 anim")
    p.add_argument("--out", default="", help="输出目录，默认 tools/out/<name>")
    p.add_argument("--sheet", type=int, default=9, help="拼图每行列数，0=不生成")
    p.add_argument("--no-png", action="store_true", help="不输出逐帧 PNG")
    p.add_argument("--no-gif", action="store_true", help="不输出回放 GIF")
    p.add_argument("--dry-run", action="store_true", help="只打印报告，不写文件")

    p.add_argument("--spi-hz", type=int, default=DEFAULT_SPI_HZ, help="报告用的 SPI 时钟")
    p.add_argument("--flash-budget", type=int, default=DEFAULT_FLASH_BUDGET_KB,
                   help="anim 分区大小（KB），默认 4992（= 4.875MB）")

    cfg = p.parse_args(argv)
    if not cfg.demo and not cfg.input:
        p.error("要么给输入文件，要么加 --demo")
    cfg.size = parse_size(cfg.size)
    if cfg.palette:
        cfg.palette = [c.strip() for c in cfg.palette.split(",")]
        cfg.theme = "custom"
    else:
        cfg.palette = list(PALETTE_THEMES[cfg.theme])
    if len(cfg.palette) != 4:
        p.error("--palette 需要 4 个颜色：BG,MAIN,GLOW,WHITE")
    if cfg.out:
        cfg.out = Path(cfg.out)
    return cfg


def main(argv=None) -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    cfg = build_cfg(argv)
    pal_rgb = np.array([hex_to_rgb(c) for c in cfg.palette], dtype=np.uint8)
    bg_rgb = pal_rgb[0]

    # ---- 1. 取帧（原始尺寸） ----
    if cfg.demo:
        src_name = "内置示例（3.6s 星星眼）"
        raw = list(iter_demo_frames(cfg))
    else:
        path = Path(cfg.input)
        if not path.exists():
            print(f"文件不存在：{path}", file=sys.stderr)
            return 2
        src_name = path.name
        try:
            raw = load_raw_frames(path, cfg)
        except SystemExit as e:
            print(str(e), file=sys.stderr)
            return 4

    if cfg.max_frames and len(raw) > cfg.max_frames:
        raw = raw[:cfg.max_frames]

    # ---- 2. 按帧号截取（在时间裁剪之后再做一层） ----
    total_raw = len(raw)
    if cfg.start_frame > 0:
        raw = raw[cfg.start_frame:]
    if cfg.end_frame >= 0:
        raw = raw[:max(0, cfg.end_frame - cfg.start_frame + 1)]

    if not raw:
        print(f"没取到任何帧（共 {total_raw} 帧，检查 --start/--end/--start-frame/--end-frame）",
              file=sys.stderr)
        return 5

    # ---- 3. 摆到画布上：等比适配 → zoom → pan → 超出裁剪 / 不足补黑 ----
    frames = [compose_canvas(f, cfg) for f in raw]

    # ---- 4. 量化 ----
    idxs = [quantize(flatten_rgba(im, bg_rgb), pal_rgb, cfg) for im in frames]
    shape = idxs[0].shape

    # ---- 3. 裁剪（并集包围盒，保证每帧尺寸一致） ----
    if cfg.trim:
        x0, y0, x1, y1 = union_bbox(idxs, cfg.trim_pad, shape, cfg.trim_min)
        idxs = [a[y0:y1 + 1, x0:x1 + 1] for a in idxs]
    else:
        x0 = y0 = 0

    h, w = idxs[0].shape
    if w == 0 or h == 0:
        print("裁剪后区域为空：整段动画都是背景色？试试 --no-trim 或调低 --th-bg",
              file=sys.stderr)
        return 6

    stride = (w + 3) // 4 if cfg.bpp == 2 else (w + 7) // 8
    frame_bytes = stride * h

    # ---- 4. 报告 ----
    counts = np.bincount(np.stack(idxs).ravel(), minlength=4)[:4]
    hist = counts / max(1, int(counts.sum())) * 100.0
    report = build_report(cfg, src_name, (x0, y0), (h, w), len(idxs), frame_bytes, hist)
    print(report)

    if cfg.dry_run:
        print("\n[dry-run] 未写入任何文件")
        return 0

    # ---- 5. 落盘 ----
    outdir = cfg.out or Path(__file__).resolve().parent / "out" / cfg.name
    outdir.mkdir(parents=True, exist_ok=True)

    if not cfg.no_png:
        write_pngs(outdir, idxs, pal_rgb)
    if cfg.sheet > 0:
        write_sheet(outdir, idxs, pal_rgb, cfg.sheet)
    if not cfg.no_gif:
        write_gif(outdir, idxs, pal_rgb, cfg.fps)
    hdr = write_header(outdir, cfg.name, idxs, pal_rgb, cfg, src_name, (x0, y0))

    (outdir / "report.txt").write_text(report + "\n", encoding="utf-8")

    print(f"\n输出目录: {outdir}")
    for f in sorted(outdir.iterdir()):
        print(f"  {f.name}{'/' if f.is_dir() else ''}")
    print(f"\n头文件: {hdr}")
    print(f"帧数据: {human(frame_bytes * len(idxs))}（flash .rodata，不占 RAM）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
