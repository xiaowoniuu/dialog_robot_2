#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
anim_studio.py —— 表情动画调试台（图形界面）

双击 tools/StartAnimStudio.bat 启动，也可以：
    python tools/anim_studio.py [动画文件]

左边是"画布"：把素材像 PS 一样摆进 320x170 的画布里 ——
    · 鼠标拖动：平移内容
    · 滚轮：以光标为中心缩放
    · 超出画布的部分被裁掉，不足的地方补黑
    · 时间轴拖到任意帧，可以把当前帧设为【起始帧】或【结束帧】
右边是输出参数和日志。点【开始转换】就把画布设定交给 anim2frames.py 出帧。
"""

from __future__ import annotations

import queue
import re
import subprocess
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CLI = HERE / "anim2frames.py"
OUT_ROOT = HERE / "out"

sys.path.insert(0, str(HERE))
import studio_common as S          # 表情表 / 部署 / 会话记忆（和 ExpressionStudio 共用）
try:
    import anim2frames as A          # 复用抽帧/合成/打包逻辑，保证与命令行一致
except Exception as e:               # pragma: no cover
    print(f"无法加载 anim2frames.py：{e}", file=sys.stderr)
    raise

try:
    from PIL import Image, ImageDraw, ImageTk
except Exception:                    # pragma: no cover
    Image = ImageTk = None

FILE_TYPES = [
    ("动画 / 图片", "*.mp4 *.mov *.webm *.mkv *.avi *.gif *.webp *.png *.jpg *.jpeg"),
    ("所有文件", "*.*"),
]

C_IDENT = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")

# 配色主题（键名与 anim2frames.PALETTE_THEMES 一致）
#   default = 跟随 main/face.c 的亮白主体 + 中性暗灰光晕
#   white   = 纯白高对比
#   cyan    = 旧的蓝绿霓虹（老素材按青色做过时用）
THEME_CHOICES = {
    "default（跟随固件·白）": "default",
    "white（纯白）": "white",
    "cyan（旧蓝绿）": "cyan",
}

MARGIN = 56          # 画布四周露出的"内容溢出区"像素
VIEW_SCALE = 1.5     # 画布显示放大倍数
MAX_CACHE = 240      # 预览最多缓存多少帧


class Studio:
    def __init__(self, root: tk.Tk, initial: str | None = None,
                 expr_key: str | None = None, session: dict | None = None,
                 on_deployed=None, on_close=None):
        self.root = root
        self.proc: subprocess.Popen | None = None
        self.q: queue.Queue = queue.Queue()
        self.photo = None

        # 绑定到某个表情时（由 StartExpressionStudio 打开）：转换产物直接归它
        self.expr_key = expr_key
        self.on_deployed = on_deployed
        self.on_close = on_close

        # ---- 画布状态 ----
        self.frames: list[Image.Image] = []
        self.frame_idx = 0
        self.zoom = 1.0
        self.pan_x = 0
        self.pan_y = 0
        self.loading = False

        self.drag_from = None
        self.pan_from = (0, 0)
        self.playing = False

        if expr_key:
            root.title(f"编辑表情动画 · {S.expr_cn(expr_key)}（{expr_key}）")
        else:
            root.title("ESP 表情动画调试台  ·  画布摆位 / 帧范围 / 导出帧数据")
        root.geometry("1180x840")
        root.minsize(1000, 720)

        self.v_file = tk.StringVar(value=initial or "")
        self.v_name = tk.StringVar()
        self.v_size = tk.StringVar(value="320x170")
        self.v_fps = tk.StringVar(value="15")
        self.v_bpp = tk.StringVar(value="2 bpp")
        self.v_quant = tk.StringVar(value="luma（亮度分档）")
        self.v_theme = tk.StringVar(value="default（跟随固件·白）")
        self.v_rotate = tk.StringVar(value="0°")
        self.v_fit = tk.StringVar(value="contain")
        self.v_trim = tk.BooleanVar(value=True)
        self.v_zoom = tk.StringVar(value="1.000")
        self.v_panx = tk.StringVar(value="0")
        self.v_pany = tk.StringVar(value="0")
        self.v_start = tk.StringVar(value="0")
        self.v_end = tk.StringVar(value="-1")
        self.v_frame = tk.StringVar(value="帧 0 / 0")

        self._build()
        if session:
            self._apply_session(session)
        if initial:
            self.v_file.set(initial)
        self._detect_name()
        root.protocol("WM_DELETE_WINDOW", self._on_close)
        root.after(100, self._poll)

    # ------------------------------------------------------------ 界面

    def _build(self):
        if self.expr_key:
            head = ttk.Frame(self.root)
            head.pack(fill="x", padx=10, pady=(8, 0))
            ttk.Label(head, text=f"目标表情：{S.expr_cn(self.expr_key)}（{self.expr_key}）",
                      font=("Microsoft YaHei UI", 11, "bold")).pack(side="left")
            ttk.Label(head, foreground="#5c6b74",
                      text="  转换后点【装入该表情的帧数据】→ 立即回 ExpressionStudio 预览"
                      ).pack(side="left")

        # ---- 文件行 ----
        top = ttk.LabelFrame(self.root, text=" 1. 选择动画 ")
        top.pack(fill="x", padx=10, pady=(10, 6))

        ttk.Entry(top, textvariable=self.v_file).pack(
            side="left", fill="x", expand=True, padx=(10, 6), pady=8)
        ttk.Button(top, text="浏览…", command=self._browse).pack(side="left", padx=4)
        ttk.Button(top, text="用内置示例", command=self._use_demo).pack(side="left", padx=4)
        self.btn_load = ttk.Button(top, text="载入预览", command=self._load)
        self.btn_load.pack(side="left", padx=(4, 10))

        # ---- 主体：左画布 / 右参数 ----
        body = ttk.PanedWindow(self.root, orient="horizontal")
        body.pack(fill="both", expand=True, padx=10, pady=4)

        left = ttk.LabelFrame(body, text=" 2. 画布（拖动平移 / 滚轮缩放） ")
        body.add(left, weight=3)

        vw = int((320 + 2 * MARGIN) * VIEW_SCALE)
        vh = int((170 + 2 * MARGIN) * VIEW_SCALE)
        self.canvas = tk.Canvas(left, width=vw, height=vh, bg="#161b1f",
                                highlightthickness=0, cursor="fleur")
        self.canvas.pack(padx=8, pady=(8, 4))
        self.canvas.bind("<ButtonPress-1>", self._on_press)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<MouseWheel>", self._on_wheel)
        self.canvas.bind("<Double-Button-1>", lambda e: self._reset_canvas())

        tl = ttk.Frame(left)
        tl.pack(fill="x", padx=10, pady=(0, 8))

        self.slider = ttk.Scale(tl, from_=0, to=0, orient="horizontal",
                                command=self._on_slide)
        self.slider.pack(fill="x", pady=(0, 4))

        row = ttk.Frame(tl)
        row.pack(fill="x")
        ttk.Label(row, textvariable=self.v_frame, width=18).pack(side="left")
        ttk.Button(row, text="◀ 上一帧", command=lambda: self._step_frame(-1)).pack(side="left", padx=2)
        ttk.Button(row, text="下一帧 ▶", command=lambda: self._step_frame(1)).pack(side="left", padx=2)
        self.btn_play = ttk.Button(row, text="▶ 播放", width=8, command=self._toggle_play)
        self.btn_play.pack(side="left", padx=8)
        ttk.Button(row, text="设为起始帧", command=self._set_start).pack(side="right", padx=2)
        ttk.Button(row, text="设为结束帧", command=self._set_end).pack(side="right", padx=2)

        # ---- 右栏 ----
        right = ttk.Frame(body)
        body.add(right, weight=2)

        opt = ttk.LabelFrame(right, text=" 3. 参数 ")
        opt.pack(fill="x", pady=(0, 6))

        grid = ttk.Frame(opt)
        grid.pack(fill="x", padx=8, pady=8)

        def field(r, c, label, widget, span=1):
            ttk.Label(grid, text=label).grid(row=r, column=c * 2, sticky="w",
                                             padx=(0, 4), pady=3)
            widget.grid(row=r, column=c * 2 + 1, sticky="we", padx=(0, 12), pady=3,
                        columnspan=span)
            return widget

        grid.columnconfigure(1, weight=1)
        grid.columnconfigure(3, weight=1)

        field(0, 0, "C 符号前缀", ttk.Entry(grid, textvariable=self.v_name, width=14))
        field(0, 1, "画布尺寸", ttk.Entry(grid, textvariable=self.v_size, width=10))
        field(1, 0, "帧率 fps", ttk.Spinbox(grid, from_=1, to=60, textvariable=self.v_fps,
                                         width=8, command=self._fps_changed))
        field(1, 1, "位深", ttk.Combobox(grid, textvariable=self.v_bpp, state="readonly",
                                       values=["2 bpp", "1 bpp"], width=8))
        field(2, 0, "量化", ttk.Combobox(grid, textvariable=self.v_quant, state="readonly",
                                       values=["luma（亮度分档）", "nearest（RGB 最近邻）"],
                                       width=18))
        field(2, 1, "旋转", ttk.Combobox(grid, textvariable=self.v_rotate, state="readonly",
                                       values=["0°", "90°", "180°", "270°"], width=8))
        field(3, 0, "适配方式", ttk.Combobox(grid, textvariable=self.v_fit,
                                         state="readonly",
                                         values=["contain", "cover", "stretch"], width=10))
        field(3, 1, "自动裁白边", ttk.Checkbutton(grid, variable=self.v_trim))
        field(4, 0, "配色", ttk.Combobox(grid, textvariable=self.v_theme, state="readonly",
                                       values=list(THEME_CHOICES), width=20))
        ttk.Label(grid, text="白色 = 与几何表情一致", foreground="#666").grid(
            row=4, column=2, columnspan=2, sticky="w")

        # 缩放/平移
        pos = ttk.Frame(opt)
        pos.pack(fill="x", padx=8, pady=(0, 8))

        ttk.Label(pos, text="缩放").pack(side="left")
        e1 = ttk.Entry(pos, textvariable=self.v_zoom, width=8)
        e1.pack(side="left", padx=(2, 10))
        e1.bind("<Return>", lambda ev: self._apply_numbers())

        ttk.Label(pos, text="X").pack(side="left")
        e2 = ttk.Entry(pos, textvariable=self.v_panx, width=6)
        e2.pack(side="left", padx=(2, 10))
        e2.bind("<Return>", lambda ev: self._apply_numbers())

        ttk.Label(pos, text="Y").pack(side="left")
        e3 = ttk.Entry(pos, textvariable=self.v_pany, width=6)
        e3.pack(side="left", padx=(2, 10))
        e3.bind("<Return>", lambda ev: self._apply_numbers())

        ttk.Button(pos, text="居中重置", command=self._reset_canvas).pack(side="left")
        ttk.Button(pos, text="铺满", command=self._fill_canvas).pack(side="left", padx=4)

        # 帧范围
        fr = ttk.LabelFrame(right, text=" 4. 帧范围 ")
        fr.pack(fill="x", pady=(0, 6))

        frr = ttk.Frame(fr)
        frr.pack(fill="x", padx=8, pady=8)
        ttk.Label(frr, text="起始帧").pack(side="left")
        ttk.Spinbox(frr, from_=0, to=99999, textvariable=self.v_start, width=8).pack(
            side="left", padx=(4, 12))
        ttk.Label(frr, text="结束帧").pack(side="left")
        ttk.Spinbox(frr, from_=-1, to=99999, textvariable=self.v_end, width=8).pack(
            side="left", padx=(4, 12))
        ttk.Button(frr, text="全部", command=self._range_all).pack(side="left")

        # 日志
        logf = ttk.LabelFrame(right, text=" 5. 日志 ")
        logf.pack(fill="both", expand=True)

        self.txt = tk.Text(logf, wrap="none", height=10, bg="#101418", fg="#cfe8e4",
                           insertbackground="#cfe8e4", font=("Consolas", 9))
        sb = ttk.Scrollbar(logf, orient="vertical", command=self.txt.yview)
        self.txt.configure(yscrollcommand=sb.set)
        self.txt.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.txt.configure(state="disabled")

        # ---- 按钮行 ----
        bar = ttk.Frame(self.root)
        bar.pack(fill="x", padx=10, pady=(4, 10))

        self.btn_run = ttk.Button(bar, text="▶  开始转换", command=self._run)
        self.btn_run.pack(side="left", padx=(0, 8))
        self.btn_dry = ttk.Button(bar, text="只看预算", command=self._dry)
        self.btn_dry.pack(side="left", padx=(0, 8))
        ttk.Button(bar, text="打开输出目录", command=self._open_out).pack(side="left", padx=(0, 8))
        self.btn_deploy = ttk.Button(bar, text="装入该表情的帧数据", command=self._deploy)
        self.btn_deploy.pack(side="left", padx=(0, 8))
        if self.expr_key:
            ttk.Button(bar, text="移除该表情的动画",
                       command=self._remove).pack(side="left", padx=(0, 8))

        self.lbl_status = ttk.Label(bar, text="就绪：先点【载入预览】")
        self.lbl_status.pack(side="right")

    # ------------------------------------------------------------ 画布交互

    def _cfg(self):
        size = self.v_size.get().strip().lower().replace("×", "x")
        try:
            w, h = (int(v) for v in size.split("x"))
        except Exception:
            w, h = 320, 170
        return SimpleNamespace(size=(w, h), fit=self.v_fit.get(), zoom=self.zoom,
                               pan_x=self.pan_x, pan_y=self.pan_y)

    def _cur_frame(self):
        if not self.frames:
            return None
        i = max(0, min(len(self.frames) - 1, self.frame_idx))
        return self.frames[i]

    def _on_press(self, e):
        self.drag_from = (e.x, e.y)
        self.pan_from = (self.pan_x, self.pan_y)
        self.playing = False
        self.btn_play.configure(text="▶ 播放")

    def _on_drag(self, e):
        if self.drag_from is None or not self.frames:
            return
        dx = (e.x - self.drag_from[0]) / VIEW_SCALE
        dy = (e.y - self.drag_from[1]) / VIEW_SCALE
        self.pan_x = int(round(self.pan_from[0] + dx))
        self.pan_y = int(round(self.pan_from[1] + dy))
        self.v_panx.set(str(self.pan_x))
        self.v_pany.set(str(self.pan_y))
        self._redraw()

    def _on_wheel(self, e):
        if not self.frames:
            return
        factor = 1.08 if e.delta > 0 else 1 / 1.08

        # 以光标所在的内容点为锚：缩放前后该点保持不动
        cfg = self._cfg()
        frame = self._cur_frame()
        cx = e.x / VIEW_SCALE - MARGIN
        cy = e.y / VIEW_SCALE - MARGIN

        x0, y0, nw, nh = A.content_rect(frame, cfg)
        u = (cx - x0) / max(1, nw)
        v = (cy - y0) / max(1, nh)

        self.zoom = max(0.05, min(8.0, self.zoom * factor))
        cfg = self._cfg()
        _, _, nw2, nh2 = A.content_rect(frame, cfg)
        self.pan_x = int(round(cx - u * nw2 - (cfg.size[0] - nw2) // 2))
        self.pan_y = int(round(cy - v * nh2 - (cfg.size[1] - nh2) // 2))

        self.v_zoom.set(f"{self.zoom:.3f}")
        self.v_panx.set(str(self.pan_x))
        self.v_pany.set(str(self.pan_y))
        self._redraw()

    def _apply_numbers(self):
        try:
            self.zoom = float(self.v_zoom.get())
            self.pan_x = int(float(self.v_panx.get()))
            self.pan_y = int(float(self.v_pany.get()))
        except ValueError:
            pass
        self._redraw()

    def _reset_canvas(self):
        self.zoom, self.pan_x, self.pan_y = 1.0, 0, 0
        self.v_zoom.set("1.000")
        self.v_panx.set("0")
        self.v_pany.set("0")
        self._redraw()

    def _fill_canvas(self):
        """铺满：等比放大到刚好盖住画布（cover）。"""
        self.v_fit.set("cover")
        self.zoom, self.pan_x, self.pan_y = 1.0, 0, 0
        self.v_zoom.set("1.000")
        self.v_panx.set("0")
        self.v_pany.set("0")
        self._redraw()

    def _redraw(self):
        frame = self._cur_frame()
        if frame is None:
            return

        cfg = self._cfg()
        W, H = cfg.size
        canvas_img = A.compose_canvas(frame, cfg)

        view = Image.new("RGB", (W + 2 * MARGIN, H + 2 * MARGIN), (22, 26, 30))
        x, y, nw, nh = A.content_rect(frame, cfg)
        full = frame.convert("RGB").resize((nw, nh), Image.LANCZOS)
        view.paste(Image.eval(full, lambda v: v // 3), (MARGIN + x, MARGIN + y))
        view.paste(canvas_img, (MARGIN, MARGIN))

        d = ImageDraw.Draw(view)
        d.rectangle([MARGIN - 1, MARGIN - 1, MARGIN + W, MARGIN + H],
                    outline=(0, 190, 170))

        view = view.resize((int(view.width * VIEW_SCALE), int(view.height * VIEW_SCALE)),
                           Image.NEAREST)
        self.canvas.configure(width=view.width, height=view.height)
        self.photo = ImageTk.PhotoImage(view)
        self.canvas.delete("all")
        self.canvas.create_image(0, 0, anchor="nw", image=self.photo)

        self.v_frame.set(f"帧 {self.frame_idx} / {max(0, len(self.frames) - 1)}")

    # ------------------------------------------------------------ 帧操作

    def _on_slide(self, _v):
        if not self.frames:
            return
        self.frame_idx = int(float(self.slider.get()))
        self._redraw()

    def _step_frame(self, d):
        if not self.frames:
            return
        self.frame_idx = max(0, min(len(self.frames) - 1, self.frame_idx + d))
        self.slider.set(self.frame_idx)
        self._redraw()

    def _toggle_play(self):
        if not self.frames:
            return
        self.playing = not self.playing
        self.btn_play.configure(text="❚❚ 暂停" if self.playing else "▶ 播放")
        if self.playing:
            self._play_tick(time.perf_counter())

    def _play_tick(self, last):
        if not self.playing or not self.frames:
            return
        now = time.perf_counter()
        try:
            fps = float(self.v_fps.get())
        except ValueError:
            fps = 15.0
        if (now - last) * 1000 >= 1000.0 / max(1.0, fps):
            self.frame_idx = (self.frame_idx + 1) % len(self.frames)
            self.slider.set(self.frame_idx)
            self._redraw()
            last = now
        self.root.after(15, lambda: self._play_tick(last))

    def _set_start(self):
        if not self.frames:
            return
        self.v_start.set(str(self.frame_idx))

    def _set_end(self):
        if not self.frames:
            return
        self.v_end.set(str(self.frame_idx))

    def _range_all(self):
        self.v_start.set("0")
        self.v_end.set("-1")

    # ------------------------------------------------------------ 载入

    def _browse(self):
        path = filedialog.askopenfilename(filetypes=FILE_TYPES)
        if path:
            self.v_file.set(path)
            self._detect_name()

    def _use_demo(self):
        self.v_file.set("")
        self.v_name.set("demo")
        self._load()

    def _detect_name(self):
        if self.expr_key:          # 绑定了表情：产物目录名固定 = 表情名
            self.v_name.set(self.expr_key)
            return
        p = self.v_file.get().strip()
        if not p:
            return
        stem = re.sub(r"[^A-Za-z0-9_]", "_", Path(p).stem).strip("_") or "anim"
        if stem[0].isdigit():
            stem = "a" + stem
        self.v_name.set(stem)

    def _fps_changed(self):
        if self.frames:
            self.lbl_status.configure(text="帧率已改：请重新点【载入预览】以对齐帧号")

    def _load(self):
        if self.loading:
            return
        self.loading = True
        self.btn_load.configure(state="disabled")
        self.lbl_status.configure(text="正在抽帧…")

        demo = not self.v_file.get().strip()
        path = None if demo else self.v_file.get().strip()
        if path and not Path(path).exists():
            messagebox.showerror("文件不存在", path)
            self.loading = False
            self.btn_load.configure(state="normal")
            return

        try:
            fps = float(self.v_fps.get())
        except ValueError:
            fps = 15.0
        size = self.v_size.get().strip() or "320x170"
        rot = self.v_rotate.get().rstrip("°")

        def work():
            try:
                argv = ["--fps", f"{fps:g}", "--size", size]
                if rot != "0":
                    argv += ["--rotate", rot]
                argv.append("--demo" if demo else path)
                acfg = A.build_cfg(argv)
                frames = list(A.iter_demo_frames(acfg)) if demo \
                    else A.load_raw_frames(Path(path), acfg)
            except Exception as e:
                self.q.put(("log", f"[载入失败] {e}"))
                frames = None
            self.q.put(("loaded", frames))

        threading.Thread(target=work, daemon=True).start()

    def _on_loaded(self, frames):
        self.loading = False
        self.btn_load.configure(state="normal")
        if not frames:
            self.lbl_status.configure(text="载入失败，看日志")
            return

        if len(frames) > MAX_CACHE:
            self._log(f"[提示] 共 {len(frames)} 帧，预览只缓存前 {MAX_CACHE} 帧；"
                      f"转换仍会处理全部帧")
            frames = frames[:MAX_CACHE]

        self.frames = frames
        self.frame_idx = 0
        self.slider.configure(to=max(0, len(frames) - 1))
        self.slider.set(0)
        self.v_start.set("0")
        self.v_end.set(str(len(frames) - 1))
        self._redraw()
        self.lbl_status.configure(text=f"已载入 {len(frames)} 帧（拖动摆位 / 滚轮缩放）")

    # ------------------------------------------------------------ 运行

    def _collect(self, dry: bool) -> list[str] | None:
        demo = not self.v_file.get().strip()
        name = self.v_name.get().strip() or "anim"
        if not C_IDENT.match(name):
            messagebox.showerror("名字不合法",
                                 f"「{name}」不能直接当 C 标识符。\n"
                                 "只允许字母、数字、下划线，且不能以数字开头。")
            return None

        size = self.v_size.get().strip().lower().replace("×", "x")
        if not re.match(r"^\d{1,4}x\d{1,4}$", size):
            messagebox.showerror("尺寸不对", "形如 320x170")
            return None

        try:
            fps = float(self.v_fps.get())
            start = int(self.v_start.get() or 0)
            end = int(self.v_end.get() or -1)
            zoom = float(self.v_zoom.get() or 1.0)
            panx = int(float(self.v_panx.get() or 0))
            pany = int(float(self.v_pany.get() or 0))
        except ValueError:
            messagebox.showerror("参数不对", "检查帧率 / 帧范围 / 缩放 / 偏移")
            return None

        args = [sys.executable, str(CLI)]
        if demo:
            args.append("--demo")
        else:
            path = Path(self.v_file.get().strip())
            if not path.exists():
                messagebox.showerror("文件不存在", str(path))
                return None
            args.append(str(path))

        args += ["--name", name,
                 "--size", size,
                 "--fps", f"{fps:g}",
                 "--bpp", "2" if self.v_bpp.get().startswith("2") else "1",
                 "--quant", "luma" if self.v_quant.get().startswith("luma") else "nearest",
                 "--theme", THEME_CHOICES.get(self.v_theme.get(), "default"),
                 "--fit", self.v_fit.get(),
                 "--zoom", f"{zoom:g}",
                 "--pan-x", str(panx),
                 "--pan-y", str(pany),
                 "--out", str(OUT_ROOT / name)]

        if start > 0:
            args += ["--start-frame", str(start)]
        if end >= 0:
            args += ["--end-frame", str(end)]
        rot = self.v_rotate.get().rstrip("°")
        if rot != "0":
            args += ["--rotate", rot]
        if not self.v_trim.get():
            args.append("--no-trim")
        if dry:
            args.append("--dry-run")
        return args

    def _run(self):
        args = self._collect(dry=False)
        if args:
            self._start(args, dry=False)

    def _dry(self):
        args = self._collect(dry=True)
        if args:
            self._start(args, dry=True)

    def _start(self, args: list[str], dry: bool):
        self.playing = False
        self.btn_play.configure(text="▶ 播放")
        self.btn_run.configure(state="disabled")
        self.btn_dry.configure(state="disabled")
        self.lbl_status.configure(text="转换中…")
        self._log("")
        self._log("$ " + " ".join(args[1:]))

        def worker():
            try:
                flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
                p = subprocess.Popen(args, cwd=str(ROOT),
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, encoding="utf-8", errors="replace",
                                     creationflags=flags)
                self.proc = p
                for line in p.stdout:
                    self.q.put(("log", line.rstrip("\n")))
                rc = p.wait()
            except Exception as e:                   # pragma: no cover
                self.q.put(("log", f"[错误] {e}"))
                rc = -1
            finally:
                self.proc = None
            self.q.put(("done", rc, dry))

        threading.Thread(target=worker, daemon=True).start()

    def _deploy(self):
        """把 out/<name>/frames.h 装进 main/anim/<表情>.h（会被打包进 anim.bin）。

        ★每个表情各存一份，编辑别的表情不会把这份顶掉。
        ★符号前缀会改成表情名（ANGRY_* / angry_frames / angry_pal），
          所以输出目录叫什么都行。
        """
        name = self.v_name.get().strip() or "anim"
        src = OUT_ROOT / name / "frames.h"
        if not src.exists():
            messagebox.showinfo("还没有产物",
                                f"先点【开始转换】生成 {src.name}，再点这里。")
            return

        key = self.expr_key or name
        if not S.is_expr(key):
            messagebox.showerror(
                "不知道装给哪个表情",
                f"「{key}」不是表情名。\n\n"
                "请从 StartExpressionStudio 里选一个表情再打开本编辑台，"
                "或者用 --expr=<表情> 启动。")
            return

        if not self.v_bpp.get().startswith("2"):
            messagebox.showerror(
                "固件只支持 2 bpp",
                "gfx 里只有 gfx_blit_2bpp()，1 bpp 的帧画不出来。\n\n"
                "请把【位深】改回 2 bpp，重新点【开始转换】后再部署。")
            return

        try:
            preview = S.rename_symbols(src.read_text(encoding="utf-8"), name, key)
        except OSError as e:
            messagebox.showerror("读取失败", str(e))
            return

        dst = S.slot_path(key)
        rep = S.slot_report()
        after_kb = sum(v["kb"] for k, v in rep.items() if k != key) \
            + S.frames_kb(preview, key)
        msg = (f"将把 tools/out/{name}/frames.h 装成：\n{dst}\n\n"
               f"目标表情：{S.expr_cn(key)}（{S.expr_macro(key)}）\n"
               f"画幅：{S.frame_summary(preview, key)}\n"
               f"装完后帧数据合计：{after_kb:.0f} KB"
               f"（软上限 {S.ANIM_BUDGET_KB} KB）\n\n"
               "其他表情的动画不受影响。旧文件会备份为 .h.bak。\n"
               "之后需要 idf.py flash 才会进设备（只重烧 anim 分区）。\n")
        if self.on_deployed:
            msg += "ExpressionStudio 会立刻用新帧刷新预览。\n"
        if after_kb > S.ANIM_BUDGET_KB:
            msg += ("\n⚠ 帧数据偏多，anim 分区（约 4.8 MB）可能装不下 —— "
                    "考虑少做几个表情，或者把画幅裁小一点。\n")
        if not messagebox.askokcancel("装进固件", msg + "\n确定？"):
            return

        try:
            dst, txt = S.install_frames(key, src)
        except (OSError, ValueError) as e:
            messagebox.showerror("部署失败", str(e))
            return

        S.save_session(key, self._session_data())
        self._log(f"[部署] {src} -> {dst}")
        self._log(f"        目标表情 = {S.expr_macro(key)} · {S.frame_summary(txt, key)}")
        self._log(f"        已装：{'、'.join(S.installed_keys()) or '（空）'}")
        self.lbl_status.configure(text=f"已装入：{S.expr_cn(key)}（{key}）")
        if self.on_deployed:
            self.on_deployed(key)

        messagebox.showinfo(
            "已装入",
            f"帧数据已写入，目标表情 = {S.expr_cn(key)}（{key}）。\n"
            f"当前已装动画：{'、'.join(S.expr_cn(k) for k in S.installed_keys())}\n\n"
            + ("ExpressionStudio 已刷新预览。\n\n" if self.on_deployed else "")
            + "下一步在 ESP-IDF 终端执行：\n"
              "    idf.py build flash monitor\n"
              f"然后敲 `face {key}` 看效果。")

    def _remove(self):
        """删掉当前表情的动画 —— 它回到 face.c 的几何绘制，释放 flash。"""
        key = self.expr_key
        if not key or not S.slot_path(key).exists():
            messagebox.showinfo("没有可删的动画",
                                f"{S.expr_cn(key) if key else '这个表情'}目前没有帧动画。")
            return
        if not messagebox.askokcancel(
                "移除该表情的动画",
                f"删除 main/anim/{key}.h，重新 flash 后它就回到几何绘制。\n\n"
                f"「{S.expr_cn(key)}」会回到 face.c 的几何绘制；"
                "其他表情的动画不受影响。\n\n确定？"):
            return
        removed = S.remove_slot(key)
        self._log(f"[移除] main/anim/{key}.h → {'已删除' if removed else '不存在'}")
        self.lbl_status.configure(text=f"已移除：{S.expr_cn(key)}（{key}）")
        if self.on_deployed:
            self.on_deployed(key)
        messagebox.showinfo("已移除",
                            f"「{S.expr_cn(key)}」已恢复成几何绘制。\n\n"
                            "记得 idf.py flash 更新设备（只重烧 anim 分区）。")

    # ---- 编辑现场（源文件 / 缩放 / 帧范围…），下次打开同一个表情时恢复 ----

    def _session_data(self) -> dict:
        return {
            "file": self.v_file.get().strip(),
            "size": self.v_size.get(),
            "fps": self.v_fps.get(),
            "bpp": self.v_bpp.get(),
            "quant": self.v_quant.get(),
            "theme": self.v_theme.get(),
            "rotate": self.v_rotate.get(),
            "fit": self.v_fit.get(),
            "trim": bool(self.v_trim.get()),
            "zoom": self.v_zoom.get(),
            "pan_x": self.v_panx.get(),
            "pan_y": self.v_pany.get(),
            "start": self.v_start.get(),
            "end": self.v_end.get(),
        }

    def _apply_session(self, s: dict):
        pairs = (
            (self.v_file, "file"), (self.v_size, "size"), (self.v_fps, "fps"),
            (self.v_bpp, "bpp"), (self.v_quant, "quant"), (self.v_theme, "theme"),
            (self.v_rotate, "rotate"),
            (self.v_fit, "fit"), (self.v_zoom, "zoom"), (self.v_panx, "pan_x"),
            (self.v_pany, "pan_y"), (self.v_start, "start"), (self.v_end, "end"),
        )
        for var, key in pairs:
            if key in s and s[key] not in (None, ""):
                try:
                    var.set(s[key])
                except Exception:
                    pass
        if "trim" in s:
            self.v_trim.set(bool(s["trim"]))
        try:
            self.zoom = float(self.v_zoom.get())
            self.pan_x = int(float(self.v_panx.get()))
            self.pan_y = int(float(self.v_pany.get()))
        except ValueError:
            pass

    def _open_out(self):
        name = self.v_name.get().strip()
        target = OUT_ROOT / name if name else OUT_ROOT
        if not target.exists():
            target = OUT_ROOT
        if not target.exists():
            messagebox.showinfo("还没有产物", "先点【开始转换】生成一次。")
            return
        import os
        os.startfile(str(target))          # noqa: S606

    # ------------------------------------------------------------ 事件泵

    def _log(self, s: str):
        self.txt.configure(state="normal")
        self.txt.insert("end", s + "\n")
        self.txt.see("end")
        self.txt.configure(state="disabled")

    def _poll(self):
        try:
            while True:
                item = self.q.get_nowait()
                if item[0] == "log":
                    self._log(item[1])
                elif item[0] == "loaded":
                    self._on_loaded(item[1])
                elif item[0] == "done":
                    self._finish(item[1], item[2])
        except queue.Empty:
            pass
        self.root.after(100, self._poll)

    def _finish(self, rc: int, dry: bool):
        self.btn_run.configure(state="normal")
        self.btn_dry.configure(state="normal")
        if rc == 0:
            self.lbl_status.configure(text="完成" + ("（仅预算）" if dry else ""))
        else:
            self.lbl_status.configure(text=f"失败（退出码 {rc}）")

    def _on_close(self):
        if self.proc and self.proc.poll() is None:
            if not messagebox.askokcancel("正在转换", "转换还没结束，确定要退出吗？"):
                return
            try:
                self.proc.kill()
            except Exception:
                pass
        self.playing = False
        S.save_session(self.expr_key or self.v_name.get().strip(), self._session_data())
        if self.on_close:
            try:
                self.on_close()
            except Exception:
                pass
        self.root.destroy()


def main() -> int:
    initial = None
    expr = None
    for a in sys.argv[1:]:
        if a.startswith("--expr="):
            expr = a.split("=", 1)[1].strip().lower() or None
            continue
        if a.startswith("--"):
            continue
        if Path(a).exists():
            initial = str(Path(a).resolve())
            break

    root = tk.Tk()
    Studio(root, initial, expr_key=expr,
           session=S.load_sessions().get(expr) if expr else None)

    if "--selftest" in sys.argv:
        root.after(600, root.destroy)

    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
