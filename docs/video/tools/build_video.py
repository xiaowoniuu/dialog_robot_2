# -*- coding: utf-8 -*-
"""
卡片 + 旁白 + 字幕 → 粗剪 mp4（无实拍版骨架）

用法：
    python docs/video/tools/build_video.py                  # 全流程
    python docs/video/tools/build_video.py --skip-tts       # 只重截图/重合成
    python docs/video/tools/build_video.py --only 05        # 只跑某一段（调试用）
    python docs/video/tools/build_video.py --voice zh-CN-YunjianNeural --rate=-2%

产物：
    docs/video/out/voice/00.mp3 …        每段配音
    docs/video/out/voice/00.json         词级时间戳
    docs/video/out/cards/00.png …        1920×1080 卡片
    docs/video/out/rough.mp4             无字幕版
    docs/video/out/粗剪_v1.mp4           烧入字幕的成品
    docs/video/out/sub.srt               与音轨严格对齐的字幕

要点：
    · 字幕时间轴由 edge-tts 的词级时间戳反推，不是按字数估算，改稿后重跑即可；
    · 每段之间留 gap 秒气口，剪辑时正好是实拍插入点；
    · 实拍素材后续直接替换某段画面即可，音轨和字幕不用重做。
"""

import argparse
import asyncio
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
VIDEO_DIR = os.path.abspath(os.path.join(HERE, ".."))
OUT_DIR = os.path.join(VIDEO_DIR, "out")
sys.path.insert(0, HERE)

import anim_cards as AC  # noqa: E402  卡片逐行渐显
import build_srt as S  # noqa: E402  复用分段文本与切条规则

FFMPEG = "ffmpeg"
FFPROBE = "ffprobe"
CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"

DEFAULT_VOICE = "zh-CN-YunxiNeural"
DEFAULT_RATE = "-2%"


# --------------------------------------------------------------------------
# 小工具
# --------------------------------------------------------------------------
def run(cmd, cwd=None, retries=1, delay=0.4):
    last = None
    for n in range(retries):
        p = subprocess.run(cmd, cwd=cwd, capture_output=True)
        if p.returncode == 0:
            return p.stdout
        last = p
        if n + 1 < retries:
            time.sleep(delay)
    raise RuntimeError(
        "命令失败：%s\n%s" % (" ".join(map(str, cmd)),
                             last.stderr.decode("utf-8", "ignore")[-1500:])
    )


def audio_dur(path):
    out = run([FFPROBE, "-v", "error", "-show_entries", "format=duration",
               "-of", "csv=p=0", path], retries=3, delay=0.6)
    return float(out.decode().strip())


def mkdir(p):
    os.makedirs(p, exist_ok=True)
    return p


# --------------------------------------------------------------------------
# 1 · 配音（edge-tts，带词级时间戳）
# --------------------------------------------------------------------------
async def synth(text, voice, rate, mp3_path, json_path):
    import edge_tts

    comm = edge_tts.Communicate(text, voice, rate=rate, boundary="WordBoundary")
    words, buf = [], bytearray()
    async for ch in comm.stream():
        if ch["type"] == "audio":
            buf.extend(ch["data"])
        elif ch["type"] == "WordBoundary":
            words.append([ch["text"],
                          ch["offset"] / 1e7,
                          (ch["offset"] + ch["duration"]) / 1e7])

    with open(mp3_path, "wb") as f:
        f.write(bytes(buf))
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(words, f, ensure_ascii=False, indent=1)
    return words


def do_tts(args, idx_list):
    voice_dir = mkdir(os.path.join(OUT_DIR, "voice"))
    for i in idx_list:
        name, body = S.SECTIONS[i]
        mp3 = os.path.join(voice_dir, "%02d.mp3" % i)
        js = os.path.join(voice_dir, "%02d.json" % i)
        if args.skip_tts and os.path.exists(mp3):
            continue
        print("[tts] %02d %s" % (i, name), end="  ", flush=True)
        words = asyncio.run(synth(body, args.voice, args.rate, mp3, js))
        print("%.1fs / %d 词" % (audio_dur(mp3), len(words)))


# --------------------------------------------------------------------------
# 2 · 卡片 → PNG
# --------------------------------------------------------------------------
def do_png(args, idx_list):
    """返回 {段号: (png 列表, 每块的文字)}；非动画模式只有一张图。"""
    card_dir = mkdir(os.path.join(OUT_DIR, "cards"))
    src_dir = os.path.join(VIDEO_DIR, "cards")
    svgs = sorted(f for f in os.listdir(src_dir) if f.lower().endswith(".svg"))
    steps = {}
    for i in idx_list:
        svg = os.path.join(src_dir, svgs[i])
        if args.anim:
            adir = mkdir(os.path.join(card_dir, "anim"))
            pngs, texts = AC.render_steps(svg, adir, "%02d" % i, CHROME, run,
                                          max_steps=args.max_steps)
            steps[i] = (pngs, texts)
            print("[png] %02d %-22s %d 行" % (i, svgs[i], len(pngs)))
            continue
        png = os.path.join(card_dir, "%02d.png" % i)
        if args.skip_png and os.path.exists(png):
            continue
        from pathlib import Path
        run([CHROME, "--headless=new", "--disable-gpu", "--hide-scrollbars",
             "--force-device-scale-factor=1", "--window-size=1920,1080",
             "--default-background-color=0D1117FF",
             "--screenshot=%s" % png, Path(svg).as_uri()])
        print("[png] %02d %s" % (i, svgs[i]))
    return steps


# --------------------------------------------------------------------------
# 3 · 字幕对齐
# --------------------------------------------------------------------------
def char_times(text, words):
    """给 text 的每个字符挂上 (start, end)；对不上的字符留 None。"""
    times = [None] * len(text)
    ti = 0
    for w, s, e in words:
        w = (w or "").strip()
        if not w:
            continue
        j = text.find(w, ti)
        if j < 0:
            continue
        for k in range(len(w)):
            if j + k < len(text):
                times[j + k] = (s, e)
        ti = j + len(w)
    return times


def span_time(times, a, b):
    seg = [t for t in times[a:b] if t]
    if not seg:
        return None
    return seg[0][0], seg[-1][1]


def build_timeline(voice_dir, gap):
    """返回 (cues, total, 每段信息)。cues = [(start, end, text)]。"""
    cues, t = [], 0.0
    sections = []
    for i, (name, body) in enumerate(S.SECTIONS):
        mp3 = os.path.join(voice_dir, "%02d.mp3" % i)
        js = os.path.join(voice_dir, "%02d.json" % i)
        dur = audio_dur(mp3)
        words = []
        if os.path.exists(js):
            with open(js, encoding="utf-8") as f:
                words = json.load(f)

        pieces = S.split_cues(body)
        times = char_times(body, words) if words else [None] * len(body)

        # 先按原文定位每个 cue 的字符区间
        raw, pos = [], 0
        for cue in pieces:
            a = body.find(cue, pos)
            if a < 0:
                raw.append((cue, None))
                continue
            b = a + len(cue)
            pos = b
            raw.append((cue, span_time(times, a, b)))

        # 兜底：没有词级时间的，按字数占该段音频时长
        total_chars = sum(len(c) for c, _ in raw) or 1
        cursor = 0.0
        rows = []
        for cue, span in raw:
            if span is None:
                d = dur * len(cue) / total_chars
                span = (cursor, cursor + d)
            cursor = max(cursor, span[1])
            rows.append([cue, span[0], span[1]])

        # 钳制：最短 0.9s、不与下一条重叠、不越过段尾
        for k, row in enumerate(rows):
            row[2] = max(row[2], row[1] + 0.9)
            limit = rows[k + 1][1] - 0.05 if k + 1 < len(rows) else dur
            if row[2] > limit:
                row[2] = max(row[1] + 0.6, limit)
            row[1] = max(0.0, min(row[1], dur))
            row[2] = min(row[2], dur)

        rel = []
        for cue, s, e in rows:
            cues.append((t + s, t + e, cue))
            rel.append((s, e, cue))

        sections.append({"name": name, "dur": dur, "start": t,
                         "end": t + dur, "cues": rel})
        t += dur + gap

    return cues, t - gap, sections


def write_srt(cues, path, mark):
    """mark(start, end) 用于按段过滤（暂未使用，保留扩展）。"""
    blocks = []
    for i, (s, e, text) in enumerate(cues, 1):
        blocks.append("%d\r\n%s --> %s\r\n%s\r\n" %
                      (i, S.ts(s), S.ts(e), S.wrap(text).replace("\n", "\r\n")))
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write("\r\n".join(blocks))


# --------------------------------------------------------------------------
# 4 · 合成
# --------------------------------------------------------------------------
def render_seg(args, i, info, seg_dir):
    pngs = info.get("pngs") or [os.path.join(OUT_DIR, "cards", "%02d.png" % i)]
    mp3 = os.path.join(OUT_DIR, "voice", "%02d.mp3" % i)
    seg = os.path.join(seg_dir, "%02d.mp4" % i)
    dur = info["dur"] + args.gap
    n = len(pngs)

    cmd = [FFMPEG, "-y"]
    for p in pngs:
        cmd += ["-loop", "1", "-framerate", str(args.fps),
                "-t", "%.3f" % dur, "-i", p]
    cmd += ["-i", mp3]

    if n > 1:
        times = info["times"]
        fc = "".join("[%d:v]format=yuv420p,setsar=1[v%d];" % (j, j)
                     for j in range(n))
        prev = "v0"
        for j in range(1, n):
            fc += ("[%s][v%d]xfade=transition=fade:duration=%.2f:offset=%.3f[x%d];"
                   % (prev, j, args.fade, times[j], j))
            prev = "x%d" % j
        fc += "[%s]format=yuv420p[vout]" % prev
        if getattr(args, "debug", False):
            print("TIMES:", [round(x, 2) for x in times])
            print("FILTER:", fc[:300])
        cmd += ["-filter_complex", fc, "-map", "[vout]", "-map", "%d:a" % n]
    else:
        cmd += ["-map", "0:v", "-map", "1:a"]

    cmd += ["-af", "apad=pad_dur=%.3f" % args.gap, "-t", "%.3f" % dur,
            "-c:v", "libx264", "-preset", "veryfast", "-tune", "stillimage",
            "-pix_fmt", "yuv420p", "-crf", str(args.crf),
            "-c:a", "aac", "-b:a", "160k", "-ar", "44100", "-ac", "1",
            "-movflags", "+faststart", seg]
    if getattr(args, "debug", False):
        print(" ".join(cmd))
    run(cmd)
    return seg


def do_render(args, sections, total, steps):
    seg_dir = mkdir(os.path.join(OUT_DIR, "seg"))
    single = args.only is not None
    idxs = [int(args.only)] if single else list(range(len(sections)))
    lines = []
    for i in idxs:
        info = sections[i]
        if args.anim and i in steps:
            info["pngs"], texts = steps[i]
            info["times"] = AC.step_times(texts, info["cues"], info["dur"])
        render_seg(args, i, info, seg_dir)
        lines.append("file 'seg/%02d.mp4'" % i)
        tag = "%d 步" % len(info["pngs"]) if info.get("pngs") else "静态"
        print("[seg] %02d %-16s %6.1fs  %s" %
              (i, info["name"], info["dur"] + args.gap, tag))

    with open(os.path.join(OUT_DIR, "segments.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    name = "demo.mp4" if single else "rough.mp4"
    run([FFMPEG, "-y", "-f", "concat", "-safe", "0", "-i", "segments.txt",
         "-c", "copy", name], cwd=OUT_DIR)
    print("[out] %s  %.1fs" % (name, total))

    if single:
        return os.path.join(OUT_DIR, name)
    if args.no_subs:
        return os.path.join(OUT_DIR, name)

    vf = ("subtitles=sub.srt:force_style="
          "'FontName=Microsoft YaHei,FontSize=%d,PrimaryColour=&H00FFFFFF,"
          "OutlineColour=&H14000000,BorderStyle=1,Outline=1.2,Shadow=0.4,"
          "MarginV=%d'" % (args.sub_size, args.sub_margin))
    final = "粗剪_动画.mp4" if args.anim else "粗剪_v1.mp4"
    run([FFMPEG, "-y", "-i", "rough.mp4", "-vf", vf,
         "-c:v", "libx264", "-preset", "veryfast", "-crf", str(args.crf),
         "-c:a", "copy", "-movflags", "+faststart", final], cwd=OUT_DIR)
    return os.path.join(OUT_DIR, final)


# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--voice", default=DEFAULT_VOICE)
    ap.add_argument("--rate", default=DEFAULT_RATE)
    ap.add_argument("--gap", type=float, default=0.45)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--crf", type=int, default=20)
    ap.add_argument("--sub-len", type=int, default=13, help="单条字幕最多字数")
    ap.add_argument("--sub-size", type=int, default=20)
    ap.add_argument("--sub-margin", type=int, default=26, help="底部边距（ASS 288 基准）")
    ap.add_argument("--only", default=None, help="只处理某一段，如 05")
    ap.add_argument("--anim", action="store_true", help="卡片文字逐行渐显")
    ap.add_argument("--fade", type=float, default=0.45, help="单行淡入时长")
    ap.add_argument("--max-steps", type=int, default=10, help="每段最多分几次出现")
    ap.add_argument("--skip-tts", action="store_true")
    ap.add_argument("--skip-png", action="store_true")
    ap.add_argument("--no-subs", action="store_true")
    ap.add_argument("--debug", action="store_true", help="打印 ffmpeg 命令")
    args = ap.parse_args()

    mkdir(OUT_DIR)
    S.MAX_LINE = args.sub_len      # 影响 split_cues / wrap
    idx_list = ([int(args.only)] if args.only is not None
                else list(range(len(S.SECTIONS))))

    steps = do_png(args, idx_list)
    do_tts(args, idx_list)

    if args.only is not None and not args.anim:
        print("已跳过合成（--only 仅用于生成素材）")
        return

    voice_dir = os.path.join(OUT_DIR, "voice")
    cues, total, sections = build_timeline(voice_dir, args.gap)
    write_srt(cues, os.path.join(OUT_DIR, "sub.srt"), None)

    print("-" * 56)
    for info in sections:
        print("%-16s %s → %s" % (info["name"],
                                 S.ts(info["start"])[3:], S.ts(info["end"])[3:]))
    print("-" * 56)
    print("字幕 %d 条，全片 %s" % (len(cues), S.ts(total)))

    out = do_render(args, sections, total, steps)
    print("完成：%s" % out)


if __name__ == "__main__":
    main()
