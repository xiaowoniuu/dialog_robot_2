#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
studio_common.py —— StartAnimStudio / StartExpressionStudio 的公共部分

两个工具共用这里的三件事：
  1) 表情表（顺序 = main/face.h 的 face_expr_t，名字 = app_cli.c 的命令名）
  2) 把 tools/out/<表情>/frames.h 装进 main/anim/<表情>.h
     —— 每个表情各存一份，互不覆盖
  3) 每个表情上次的编辑现场（源文件 / 缩放 / 平移 / 帧范围…）存在
     tools/out/.expr_sessions.json，重开就能接着改

固件侧：main/anim 目录下的头文件由 tools/anim_pack.py 打包成 anim.bin，
烧进独立的 anim 分区，设备端 main/anim_store.c 用 esp_partition_mmap 读取。
装了哪几份，哪几个表情就整段由位图帧绘制；没装的仍走 face.c 的几何绘制。
这里只负责把素材落到 main/anim/，不参与编译 —— 装完重新 flash 即可。
"""

from __future__ import annotations

import json
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # dialog robot/
MAIN_DIR = ROOT / "main"
ANIM_DIR = MAIN_DIR / "anim"            # 每个表情一份 <key>.h
OUT_ROOT = HERE / "out"
STATE_PATH = OUT_ROOT / ".expr_sessions.json"

ANIM_BUDGET_KB = 1500                   # 帧数据软上限（anim 分区约 4.8MB，留足余量）

# 顺序 = face.h 里的 face_expr_t；key = app_cli.c 的命令名
EXPRESSIONS: list[tuple[str, str]] = [
    ("neutral",    "平静"),
    ("happy",      "大笑"),
    ("bliss",      "陶醉"),
    ("smug",       "得意"),
    ("confused",   "困惑"),
    ("suspicious", "鄙视"),
    ("surprised",  "惊讶"),
    ("shocked",    "震惊"),
    ("sleepy",     "困倦"),
    ("sleep",      "睡着"),
    ("angry",      "生气"),
    ("sad",        "难过"),
    ("pout",       "噘嘴"),
    ("grit",       "咬牙"),
    ("idea",       "有主意"),
    ("dizzy",      "头晕"),
    ("love",       "喜欢"),
    ("enjoy",      "享受"),
    ("sparkle",    "星星眼"),
]

EXPR_KEYS = [k for k, _ in EXPRESSIONS]
EXPR_CN = dict(EXPRESSIONS)


def expr_cn(key: str) -> str:
    return EXPR_CN.get(key, key)


def expr_macro(key: str) -> str:
    return "FACE_" + key.upper()


def is_expr(key: str) -> bool:
    return key in EXPR_CN


# ---------------------------------------------------------------- 对话触发词
#
# ★这是"一句话决定摆什么脸"的入口。
#   设备把用户的话发给大模型时，会把这些词一起写进系统提示词；
#   模型在回答开头写 [用户情绪|回答情绪]，后一段填这里配的词即可：
#
#       模型写 [neutral|哇]哇，你也太厉害了吧
#       → 喇叭念"哇，你也太厉害了吧"，屏幕切到 sparkle（星星眼）
#
# ★为什么不做成设备端运行时可编辑：
#   触发词必须【同时】进两处 —— 固件里的查表、发给模型的提示词。
#   两边不一致就会出现"模型说了个设备不认识的表情"。跟着表情动画一起
#   在这个测试台里编辑、一起重新编译，天然不会对不上。
#
# ★词表越短，模型选得越准。没绑词的表情不要硬塞。

KW_H = MAIN_DIR / "expr_keywords.h"          # 生成的 C 表
KW_STATE = OUT_ROOT / ".expr_keywords.json"  # 编辑现场（跟着 .expr_sessions.json 一起）

# 出厂默认：只给最有辨识度的几个表情配词，其余留空（= 模型不知道、不会用它）
DEFAULT_KEYWORDS: dict[str, list[str]] = {
    "sparkle":   ["哇", "崇拜", "惊喜", "惊叹", "佩服"],
    "love":      ["喜欢", "心动", "比心", "最爱"],
    "angry":     ["生气", "哼", "气死", "不服"],
    "happy":     ["哈哈", "开心", "太好了"],
    "sad":       ["难过", "委屈", "可惜"],
    "confused":  ["疑惑", "不懂", "纳闷"],
    "surprised": ["惊讶", "没想到", "真的假的"],
}


def load_keywords() -> dict[str, list[str]]:
    """当前词表：有编辑现场就用它，否则用出厂默认。"""
    d = {k: list(v) for k, v in DEFAULT_KEYWORDS.items()}
    try:
        data = json.loads(KW_STATE.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            for k, v in data.items():
                if k in EXPR_CN and isinstance(v, list):
                    d[k] = [str(x).strip() for x in v if str(x).strip()]
    except Exception:
        pass
    return d


def save_keywords(d: dict[str, list[str]]) -> None:
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    clean = {k: [w for w in v if w] for k, v in d.items() if k in EXPR_CN}
    KW_STATE.write_text(json.dumps(clean, ensure_ascii=False, indent=2), encoding="utf-8")


def expr_keywords(key: str) -> list[str]:
    return load_keywords().get(key, [])


def _c_str(s: str) -> str:
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def rebuild_keywords(d: dict[str, list[str]] | None = None) -> str:
    """生成 main/expr_keywords.h。返回一句给人看的摘要。"""
    d = load_keywords() if d is None else d
    used = [(k, v) for k, v in d.items() if v and k in EXPR_CN]

    lines = [
        "/*",
        " * expr_keywords.h —— 对话触发词（自动生成，请勿手改）",
        " *",
        " * 生成：tools/expression_studio.py 里的「对话触发词」那一行，点保存即可。",
        " *",
        " * 设备端用法（main/app_llm.c）：",
        " *   模型回答的首字符是 [用户情绪|回答情绪]。后一段除了 ASCII 表情名",
        " *   （happy / love / angry …），也可以直接写中文触发词：",
        " *       [neutral|哇]哇，你也太厉害了吧",
        " *     → 念出\"哇，你也太厉害了吧\"，屏幕切到 sparkle。",
        " *",
        " * ★表是空的也能编：设备端会退回 ASCII 表情名 + 关键词兜底。",
        " */",
        "#pragma once",
        "",
        "typedef struct {",
        "    face_expr_t         expr;",
        "    const char *const  *words;",
        "    int                 n;",
        "} expr_kw_t;",
        "",
    ]

    if not used:
        lines += ["/* 当前没有任何表情绑定触发词 */",
                  "static const expr_kw_t EXPR_KWS[1] = { { FACE_NEUTRAL, 0, 0 } };",
                  "#define EXPR_KW_COUNT 0",
                  ""]
    else:
        for k, words in used:
            lines.append("static const char *const EKW_%s[] = { %s };"
                         % (k, ", ".join(_c_str(w) for w in words)))
        lines += ["", "static const expr_kw_t EXPR_KWS[] = {"]
        for k, words in used:
            lines.append("    { %s, EKW_%s, %d }," % (expr_macro(k), k, len(words)))
        lines += ["};",
                  "#define EXPR_KW_COUNT ((int)(sizeof(EXPR_KWS) / sizeof(EXPR_KWS[0])))",
                  ""]

    KW_H.write_text("\n".join(lines), encoding="utf-8")
    return "%d 个表情 / %d 个词 → %s" % (len(used), sum(len(v) for _, v in used), KW_H.name)


# ---------------------------------------------------------------- 头文件解析

def parse_frames_header(txt: str, key: str) -> dict:
    """解析 main/anim/<key>.h 的宏（形如 ANGRY_W / ANGRY_FRAME_COUNT）。"""
    m = {k.lower(): int(v) for k, v in
         re.findall(rf"#define\s+{key.upper()}_(\w+)\s+(-?\d+)", txt)}
    return {
        "w": m.get("w", 0),
        "h": m.get("h", 0),
        "x": m.get("x", 0),
        "y": m.get("y", 0),
        "stride": m.get("stride", 0),
        "bpp": m.get("bpp", 2),
        "frame_bytes": m.get("frame_bytes", 0),
        "count": m.get("frame_count", 0),
        "ms": m.get("frame_ms", 67),
    }


def frames_kb(txt: str, key: str) -> float:
    """这份帧数据进 flash 的二进制体积（KB）。"""
    h = parse_frames_header(txt, key)
    return h["frame_bytes"] * h["count"] / 1024.0


def frame_summary(txt: str, key: str) -> str:
    h = parse_frames_header(txt, key)
    return (f"{h['w']}x{h['h']} · {h['count']} 帧 · {h['ms']} ms · "
            f"{frames_kb(txt, key):.1f} KB 进 flash")


def rename_symbols(txt: str, old: str, new: str) -> str:
    """把 <OLD>_* / <old>_frames / <old>_pal 改成 <NEW>_* 命名。

    anim2frames.py 用输出目录名做前缀，所以 out/a1__1 想装成 sparkle 时走这里。
    """
    if not old or old == new:
        return txt
    txt = txt.replace(old.upper() + "_", new.upper() + "_")
    txt = txt.replace(old + "_frames", new + "_frames")
    txt = txt.replace(old + "_pal", new + "_pal")
    return txt


# ---------------------------------------------------------------- 槽位管理

def slot_path(key: str) -> Path:
    return ANIM_DIR / f"{key}.h"


def installed_keys() -> list[str]:
    """已装动画的表情，按 face.h 的枚举顺序返回。"""
    if not ANIM_DIR.exists():
        return []
    have = {p.stem for p in ANIM_DIR.glob("*.h")}
    return [k for k in EXPR_KEYS if k in have]


def slot_report() -> dict[str, dict]:
    """{表情: {w,h,count,ms,kb}}，给界面显示用。"""
    out: dict[str, dict] = {}
    for key in installed_keys():
        try:
            txt = slot_path(key).read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        h = parse_frames_header(txt, key)
        h["kb"] = h["frame_bytes"] * h["count"] / 1024.0
        out[key] = h
    return out


def anim_installed_kb() -> float:
    """已装帧数据进 flash 的合计体积（KB）。"""
    return sum(v["kb"] for v in slot_report().values())


def install_frames(key: str, src: Path) -> tuple[Path, str]:
    """把 src(frames.h) 装成 main/anim/<key>.h。旧文件备份 .bak。

    ★2026-11-01 起不再生成登记表（anim_slots.h 已废弃）：
      帧数据不再编进 app，改由 tools/anim_pack.py 打包成 anim.bin，
      烧到独立的 anim 分区，设备端 main/anim_store.c mmap 读取。
      所以这里只负责"把素材落到 main/anim/"，编译期不再碰它。
      装完只要重新 `idf.py flash`，构建会自动重打包并只烧 anim 分区。
    """
    if not is_expr(key):
        raise ValueError(f"未知表情：{key}")
    src = Path(src)
    dst = slot_path(key)
    txt = rename_symbols(src.read_text(encoding="utf-8"), src.parent.name, key)

    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists():
        dst.replace(dst.with_suffix(".h.bak"))
    dst.write_text(txt, encoding="utf-8")
    return dst, txt


def remove_slot(key: str) -> bool:
    """删掉某个表情的动画 —— 它就回到 face.c 的几何绘制。

    登记表（anim_slots.h）已废弃，这里只删素材；重新 flash 时
    anim_pack.py 会重打包 anim.bin，设备端自然查不到这份帧数据。
    """
    p = slot_path(key)
    if not p.exists():
        return False
    p.unlink()
    return True


# ---------------------------------------------------------------- 会话记忆

def load_sessions() -> dict:
    try:
        data = json.loads(STATE_PATH.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_session(expr_key: str, data: dict) -> None:
    if not expr_key:
        return
    alldata = load_sessions()
    alldata[expr_key] = data
    try:
        STATE_PATH.parent.mkdir(parents=True, exist_ok=True)
        STATE_PATH.write_text(json.dumps(alldata, ensure_ascii=False, indent=2),
                              encoding="utf-8")
    except OSError:
        pass
