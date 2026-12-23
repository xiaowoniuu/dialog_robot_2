#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
anim_pack.py —— 把 main/anim/<表情>.h 打包成设备端可烧写的 anim.bin

为什么要有这一步
----------------
表情帧数据原来是以 `static const` 编进固件的（face.c include 一堆 anim/*.h），
后果是：
  * 8 个表情的像素就吃掉 1.7MB app 分区，factory 撑爆；
  * 改一个表情要重编整个固件（face.c 一个编译单元要吃 18MB 头文件文本，
    汇编器还崩过：BFD internal error at xtensa_load_config）；
  * 调试台改完必须重烧全量固件。

拆开以后，像素住进独立的 anim 分区，设备用 esp_partition_mmap 直接映射，
运行时可当普通内存读。于是：
  * app 分区瘦掉 1.7MB，加多少表情都不影响固件；
  * 改表情只需重烧 anim 分区（约 1.6MB，几秒）；
  * main/anim/*.h 退回"源文件"角色，不再参与编译。

文件格式（小端，与 main/anim_store.c 严格一致）
-----------------------------------------------
  偏移 0   char[4]  "ANM1"
  偏移 4   u16      version = 1
  偏移 6   u16      count
  偏移 8   u32      total_bytes
  偏移 12  u32      reserved
  偏移 16  desc[count]，每项 36 字节：
              u32 expr          face.h 里的 face_expr_t 数值
              u16 w, h          区域尺寸
              i16 x, y          画布内左上角
              u16 bpp           位深（目前只有 2）
              u16 pad           对齐填充
              u32 frame_bytes   每帧字节数 = stride * h
              u32 frame_count
              u32 frame_ms
              u32 pal_off       调色板在文件内的偏移（4 × u16 = 8 字节）
              u32 frames_off    帧数据在文件内的偏移
  之后                 数据区，各表情紧排：pal 8B + frames

用法
----
  # 打包（构建时会自动调用，一般不用手动跑）
  python tools/anim_pack.py --out build/anim.bin

  # 只看内容，不写文件
  python tools/anim_pack.py --list
"""

from __future__ import annotations

import argparse
import re
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import studio_common as S          # EXPR_KEYS（顺序 = face_expr_t）/ 头文件解析

MAGIC = b"ANM1"
VERSION = 1

HDR = struct.Struct("<4sHHII")     # 16 字节
DESC = struct.Struct("<IHHhhHHIIIII")   # 36 字节
assert HDR.size == 16 and DESC.size == 36

RE_HEX16 = re.compile(r"0x([0-9A-Fa-f]{4})")
# ★后面那个 (?!...) 不能省：调色板里的 0x075A 会被 "0x[0-9A-Fa-f]{2}" 误吃成 0x07，
#   每个表情正好多出 4 个假字节，表现为"数据比 帧数×帧长 多 4"。踩过一次。
RE_HEX8 = re.compile(r"0x([0-9A-Fa-f]{2})(?![0-9A-Fa-f])")
RE_PAL = re.compile(r"_pal\[4\]\s*=\s*\{([^}]*)\}")
# 帧数组初始化体的起点：`static const uint8_t xxx_frames[...]... = {`
# ★不能用 txt.find("_frames[")：文件头注释里就写着 `angry_frames[frame_index]`，
#   会从注释处开始扫，把后面调色板的 0xXXXX 也当成帧数据。
RE_FRAMES_HEAD = re.compile(r"static\s+const\s+uint8_t\s+\w+_frames\s*\[.*?=\s*\{", re.S)


def parse_one(path: Path) -> dict | None:
    """从一个 <表情>.h 里抠出：描述 + 调色板 + 帧字节。"""
    key = path.stem
    if key not in S.EXPR_KEYS:
        print(f"  ! 跳过 {path.name}：不是已知表情名", file=sys.stderr)
        return None

    txt = path.read_text(encoding="utf-8", errors="replace")
    m = S.parse_frames_header(txt, key)
    if not m["w"] or not m["h"] or not m["count"] or not m["frame_bytes"]:
        print(f"  ! 跳过 {path.name}：宏解析不完整 {m}", file=sys.stderr)
        return None

    pm = RE_PAL.search(txt)
    if not pm:
        print(f"  ! 跳过 {path.name}：没找到 _pal[4]", file=sys.stderr)
        return None
    pal = [int(v, 16) for v in RE_HEX16.findall(pm.group(1))]
    if len(pal) != 4:
        print(f"  ! 跳过 {path.name}：调色板不是 4 项", file=sys.stderr)
        return None

    # 帧字节：从帧数组的初始化体 `= {` 之后开始扫，避开前面的调色板。
    fm = RE_FRAMES_HEAD.search(txt)
    if not fm:
        print(f"  ! 跳过 {path.name}：没找到 _frames 数组", file=sys.stderr)
        return None
    blob = bytes(int(v, 16) for v in RE_HEX8.findall(txt[fm.end():]))

    want = m["frame_bytes"] * m["count"]
    if len(blob) != want:
        print(f"  ! 跳过 {path.name}：数据 {len(blob)} 字节 != "
              f"{m['frame_bytes']}×{m['count']} = {want}", file=sys.stderr)
        return None

    return {
        "key": key,
        "expr": S.EXPR_KEYS.index(key),      # 顺序 = face.h 的 face_expr_t
        "w": m["w"], "h": m["h"], "x": m["x"], "y": m["y"],
        "bpp": 2,
        "frame_bytes": m["frame_bytes"],
        "frame_count": m["count"],
        "frame_ms": m.get("ms", 67),         # parse_frames_header 给的键名是 ms
        "pal": pal,
        "frames": blob,
    }


def collect(anim_dir: Path) -> list[dict]:
    slots = []
    for p in sorted(anim_dir.glob("*.h")):
        it = parse_one(p)
        if it:
            slots.append(it)
    slots.sort(key=lambda s: s["expr"])
    return slots


def build_bin(slots: list[dict]) -> bytes:
    base = HDR.size + DESC.size * len(slots)
    base = (base + 3) & ~3                    # 4 字节对齐，方便设备端直接读 u16/u32

    payload = bytearray()
    descs = []
    for s in slots:
        pal_off = base + len(payload)
        payload += struct.pack("<4H", *s["pal"])
        frames_off = base + len(payload)
        payload += s["frames"]
        descs.append(DESC.pack(
            s["expr"], s["w"], s["h"], s["x"], s["y"], s["bpp"], 0,
            s["frame_bytes"], s["frame_count"], s["frame_ms"],
            pal_off, frames_off))

    total = base + len(payload)
    out = bytearray()
    out += HDR.pack(MAGIC, VERSION, len(slots), total, 0)
    for d in descs:
        out += d
    out += b"\x00" * (base - len(out))        # 补齐到 base
    out += payload
    assert len(out) == total
    return bytes(out)


def report(slots: list[dict], blob_len: int) -> None:
    print(f"anim.bin  {blob_len / 1024:.1f} KB，{len(slots)} 个表情"
          f"（分区 4.9 MB，占用 {blob_len / (0x4E0000) * 100:.1f}%）")
    for s in slots:
        print(f"  {s['key']:10s} expr={s['expr']:2d}  "
              f"{s['w']:3d}x{s['h']:<3d} @({s['x']},{s['y']})  "
              f"{s['frame_count']:3d} 帧 × {s['frame_bytes']:5d}B  "
              f"= {s['frame_count'] * s['frame_bytes'] / 1024:7.1f} KB")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="把 main/anim/*.h 打包成 anim.bin")
    ap.add_argument("--anim-dir", default=str(S.ANIM_DIR), help="源目录，默认 main/anim")
    ap.add_argument("--out", default="", help="输出文件；留空只打印报告")
    ap.add_argument("--list", action="store_true", help="只列出内容")
    args = ap.parse_args(argv)

    anim_dir = Path(args.anim_dir)
    if not anim_dir.is_dir():
        print(f"目录不存在：{anim_dir}", file=sys.stderr)
        return 1

    slots = collect(anim_dir)
    if not slots:
        # 没有任何素材也要产出一个合法的空镜像：构建流程会无条件调用本脚本，
        # 这里返回非 0 会让整个构建失败（还没做表情就想编译一下是很正常的）。
        print(f"{anim_dir} 里没有可用表情 → 生成空 anim.bin"
              f"（设备端全部走几何绘制）")

    blob = build_bin(slots)
    if slots:
        report(slots, len(blob))
    else:
        print(f"anim.bin  {len(blob)} 字节（空）")

    if args.out and not args.list:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(blob)
        print(f"→ {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
