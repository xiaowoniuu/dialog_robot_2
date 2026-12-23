# -*- coding: utf-8 -*-
"""
卡片 SVG → 「逐行出现」的步进图（做文字渐显用）

思路：
  · 卡片是手写 SVG，每行文字都是独立元素，按坐标能自动切成若干「块」；
  · 每个块生成一张「累积可见」的图 → 用 ffmpeg xfade 串起来，就是逐行淡入；
  · 出现时刻拿该块文字去匹配旁白字幕，做到「说到哪、哪就亮」。

注意：卡片上的中文必须走矢量渲染。生成式视频模型会把文字重绘成乱码。
"""

import copy
import difflib
import os
import subprocess
from xml.etree import ElementTree as ET

NS = "http://www.w3.org/2000/svg"
ET.register_namespace("", NS)

LEAF = {"text", "rect", "circle", "ellipse", "line", "path", "polygon", "polyline"}
SKIP = {"defs", "style", "title", "desc", "metadata"}


def _tag(el):
    return el.tag.split("}")[-1]


def _f(el, k, d=0.0):
    try:
        return float(el.get(k, d))
    except (TypeError, ValueError):
        return d


def _text_x(el):
    fs = _f(el, "font-size", 28)
    text = "".join(el.itertext()).strip()
    w = sum(fs * (1.0 if ord(c) > 0x2E80 else 0.55) for c in text)
    x = _f(el, "x")
    anchor = el.get("text-anchor", "start")
    if anchor == "middle":
        return x - w / 2, x + w / 2
    if anchor == "end":
        return x - w, x
    return x, x + w


def _box(el):
    """返回 (x0, x1, y0, y1)，认不出来的返回 None（当作常驻元素）。"""
    t = _tag(el)
    if t == "text":
        y = _f(el, "y")
        fs = _f(el, "font-size", 28)
        x0, x1 = _text_x(el)
        return x0, x1, y - fs * 0.85, y + fs * 0.2
    if t == "rect":
        x, y = _f(el, "x"), _f(el, "y")
        return x, x + _f(el, "width"), y, y + _f(el, "height")
    if t == "circle":
        cx, cy, r = _f(el, "cx"), _f(el, "cy"), _f(el, "r")
        return cx - r, cx + r, cy - r, cy + r
    if t == "ellipse":
        cx, cy = _f(el, "cx"), _f(el, "cy")
        rx, ry = _f(el, "rx"), _f(el, "ry")
        return cx - rx, cx + rx, cy - ry, cy + ry
    if t == "line":
        return (min(_f(el, "x1"), _f(el, "x2")), max(_f(el, "x1"), _f(el, "x2")),
                min(_f(el, "y1"), _f(el, "y2")), max(_f(el, "y1"), _f(el, "y2")))
    return None


def collect(root):
    """摊平出所有参与动画的叶子元素。全屏背景、path 装饰不参与。"""
    items = []

    def walk(el):
        for ch in list(el):
            t = _tag(ch)
            if t in SKIP:
                continue
            if t in ("g", "a", "svg"):
                walk(ch)
                continue
            if t not in LEAF:
                continue
            if t == "rect" and _f(ch, "width") >= 1900 and _f(ch, "height") >= 1000:
                continue                      # 全屏背景常驻
            b = _box(ch)
            if not b:
                continue                      # path 之类：常驻
            txt = "".join(ch.itertext()).strip() if t == "text" else ""
            items.append({"el": ch, "x0": b[0], "x1": b[1],
                          "y0": b[2], "y1": b[3], "text": txt})

    walk(root)
    return items


def group(items, y_tol=14, x_tol=24):
    """按 y 从近、x 有交叠的规则，把元素聚成「块」。"""
    items = sorted(items, key=lambda it: (it["y0"], it["x0"]))
    groups, cur = [], None
    for it in items:
        if cur is not None:
            cx0 = min(x["x0"] for x in cur)
            cx1 = max(x["x1"] for x in cur)
            cy1 = max(x["y1"] for x in cur)
            near_y = it["y0"] <= cy1 + y_tol
            overlap_x = not (it["x1"] < cx0 - x_tol or it["x0"] > cx1 + x_tol)
            if near_y:
                # 同一水平带：x 交叠就并进来，否则另起一块（如右侧插图）
                if overlap_x or len(cur) == 1 and _wide(cur[0]):
                    cur.append(it)
                    continue
        if cur:
            groups.append(cur)
        cur = [it]
    if cur:
        groups.append(cur)
    return groups


def _wide(it):
    return it["x1"] - it["x0"] > 1200


def steps_of(svg_path):
    with open(svg_path, "rb") as f:
        root = ET.fromstring(f.read())
    return root, group(collect(root))


def merge_groups(groups, limit):
    """块太多时按相邻关系合并，避免一屏内容被切成几十次淡入。"""
    n = len(groups)
    if n <= limit:
        return groups
    out = []
    for k in range(limit):
        a, b = round(k * n / limit), round((k + 1) * n / limit)
        out.append([it for g in groups[a:b] for it in g])
    return out


def render_steps(svg_path, out_dir, prefix, chrome, run, max_steps=10):
    """生成 N 张累积可见的 PNG，返回 (png 列表, 每块的文字)。"""
    root, groups = steps_of(svg_path)
    groups = merge_groups(groups, max_steps)
    base = {}
    for g in groups:
        for it in g:
            base[id(it["el"])] = it["el"].get("opacity")

    svg_tmp = os.path.join(out_dir, "_step.svg")
    pngs, texts = [], []
    for k, _ in enumerate(groups):
        for gi, g in enumerate(groups):
            for it in g:
                el = it["el"]
                o = base[id(el)]
                o = 1.0 if o in (None, "") else float(o)
                el.set("opacity", "%.3f" % (o if gi <= k else 0.0))
        with open(svg_tmp, "w", encoding="utf-8") as f:
            f.write(ET.tostring(root, encoding="unicode"))
        png = os.path.join(out_dir, "%s_%02d.png" % (prefix, k))
        from pathlib import Path
        run([chrome, "--headless=new", "--disable-gpu", "--hide-scrollbars",
             "--force-device-scale-factor=1", "--window-size=1920,1080",
             "--default-background-color=0D1117FF",
             "--screenshot=%s" % png, Path(svg_tmp).as_uri()])
        pngs.append(png)

    for g in groups:
        for it in g:
            o = base[id(it["el"])]
            if o is None:
                it["el"].attrib.pop("opacity", None)
            else:
                it["el"].set("opacity", o)

    for g in groups:
        texts.append("".join(it["text"] for it in g))
    return pngs, texts


def coverage(block, cue):
    """这块卡片文字和这句字幕是不是在说同一件事（看最长公共片段）。"""
    if not block or not cue:
        return 0.0
    sm = difflib.SequenceMatcher(None, block, cue)
    n = sm.find_longest_match(0, len(block), 0, len(cue)).size
    return n if n >= 5 and n >= 0.5 * min(len(block), len(cue)) else 0.0


def step_times(texts, cues, dur, first=0.2, min_gap=0.5, fades=0.45):
    """把每个块的出现时刻对齐到讲它的那句旁白。cues 用段内相对时间。"""
    limit = max(dur - fades - 0.1, 0.0)

    hits = []
    for txt in texts:
        hit = None
        for s, _e, c in cues:          # 取「第一次讲到它」的那句，避免抢跑
            if coverage(txt, c) > 0:
                hit = s
                break
        hits.append(hit)

    known = [i for i, h in enumerate(hits) if h is not None]
    times = [None] * len(hits)
    if not known:                      # 全没对上，均匀铺开
        return [min(first + i * 0.8, limit) for i in range(len(hits))]

    for i in range(known[0]):          # 首句之前
        times[i] = first + i * 0.8
    for i in known:
        times[i] = hits[i]

    for a, b in zip(known, known[1:]):  # 两个已知点之间线性插值
        span = max(times[b] - times[a], 0.3)
        gap_n = b - a - 1
        for k in range(1, gap_n + 1):
            times[a + k] = times[a] + span * k / (gap_n + 1)

    for k in range(1, len(hits) - known[-1]):   # 末句之后
        times[known[-1] + k] = times[known[-1]] + 0.8 * k

    out, last = [], first - min_gap
    for t in times:
        t = min(max(t, last + min_gap), limit)
        out.append(max(0.0, t))
        last = out[-1]
    return out
