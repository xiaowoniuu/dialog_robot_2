#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 模型查看器（本地网页：上传 STEP / STL，鼠标拖着转）

为什么不嵌进 Tkinter
    Tkinter 没有 WebGL，画不了几万个三角面；而且 STEP 是 B-rep 实体（不是网格），
    必须由 OpenCASCADE 这类内核解析 —— 装 Python 版 OCP 动辄几百 MB。
    所以这里只做一件事：在 127.0.0.1 起一个静态服务，把浏览器打开。
    渲染交给浏览器的 three.js + occt-import-js（WebAssembly 版 OpenCASCADE），
    这台机器上除了 Python 标准库什么都不用装。

用法
    python view3d.py                      # 打开空查看器，页面上传/拖入模型
    python view3d.py robot.step           # 顺便把模型传进去
    python view3d.py --port 8765 --no-open
    python view3d.py --offline            # 用 view3d/vendor/ 里的库（不联网）

支持格式
    STEP / STP / IGES / IGS / BREP   →  occt-import-js
    STL / OBJ / GLB / GLTF           →  three.js 自带 loader

离线
    默认从 CDN 取 three.js 与 occt-import-js。要完全离线，把这两个库放到
    tools/view3d/vendor/ 下（目录结构见 --offline 的提示），加 --offline 启动。
"""

import argparse
import json
import os
import socket
import sys
import threading
import time
import webbrowser
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
VIEWER = os.path.join(HERE, 'view3d')

THREE_CDN = 'https://unpkg.com/three@0.160.0/'
# ★主源用 unpkg：jsDelivr 在部分网络里 TLS 直接被掐（本机就是），换源只是改这一行。
#   前端还留了一份备用地址表，这里挂了也能在页面里自动重试。
OCCT_CDN = 'https://unpkg.com/occt-import-js@0.0.23/dist/occt-import-js.js'
THREE_VENDOR = './vendor/three@0.160.0/'
OCCT_VENDOR = './vendor/occt-import-js@0.0.23/occt-import-js.js'

CHUNK = 1 << 20


class Handler(SimpleHTTPRequestHandler):
    """静态文件 + 两个内部接口（预载模型列表 / 取模型字节）。"""

    # Windows 上 .js 常被注册表映射成 text/plain，ES module 会因 MIME 不符被浏览器拒收
    extensions_map = {
        **SimpleHTTPRequestHandler.extensions_map,
        '.html': 'text/html; charset=utf-8',
        '.css': 'text/css; charset=utf-8',
        '.js': 'text/javascript; charset=utf-8',
        '.mjs': 'text/javascript; charset=utf-8',
        '.json': 'application/json; charset=utf-8',
        '.wasm': 'application/wasm',
        '.stp': 'application/octet-stream',
        '.step': 'application/octet-stream',
    }

    models = []          # [(显示名, 绝对路径)]，来自命令行参数
    three_base = THREE_CDN
    occt_src = OCCT_CDN
    last_hit = time.time()

    # ---------------- 路由 ----------------
    def do_GET(self):
        Handler.last_hit = time.time()
        url = urlparse(self.path)
        path = url.path

        if path in ('/', '/index.html'):
            return self._serve_index()
        if path == '/__info':
            return self._serve_info()
        if path == '/__model':
            return self._serve_model(parse_qs(url.query))
        return super().do_GET()

    def do_HEAD(self):
        Handler.last_hit = time.time()
        if self.path.split('?')[0] in ('/', '/index.html'):
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.end_headers()
            return
        return super().do_HEAD()

    # ---------------- 内部接口 ----------------
    def _serve_index(self):
        """index.html 里的 __THREE_BASE__ / __OCCT_SRC__ 按 CDN 或 vendor 替换后发出。"""
        with open(os.path.join(VIEWER, 'index.html'), 'r', encoding='utf-8') as f:
            html = f.read()
        html = (html.replace('__THREE_BASE__', self.three_base)
                    .replace('__OCCT_SRC__', self.occt_src))
        data = html.encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def _serve_info(self):
        body = {'models': [{'name': name, 'url': '/__model?i=%d' % i}
                           for i, (name, _) in enumerate(Handler.models)]}
        return self._send_json(body)

    def _serve_model(self, query):
        try:
            idx = int((query.get('i') or ['0'])[0])
            path = Handler.models[idx][1]
        except (ValueError, IndexError):
            self.send_error(404, 'no such model')
            return
        try:
            size = os.path.getsize(path)
            self.send_response(200)
            self.send_header('Content-Type', 'application/octet-stream')
            self.send_header('Content-Length', str(size))
            self.send_header('Content-Disposition',
                             'inline; filename="%s"' % os.path.basename(path))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            with open(path, 'rb') as f:
                while True:
                    buf = f.read(CHUNK)
                    if not buf:
                        break
                    self.wfile.write(buf)
        except (OSError, BrokenPipeError) as e:
            print('读取模型失败 %s: %s' % (path, e))

    def _send_json(self, body):
        data = json.dumps(body, ensure_ascii=False).encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    # ---------------- 杂项 ----------------
    def end_headers(self):
        self.send_header('X-Content-Type-Options', 'nosniff')
        super().end_headers()

    def log_message(self, fmt, *args):
        # 默认每个请求刷一行，浏览器一开就是几十行；只留错误
        pass


def _free_port(start, tries=80):
    # ★必须 SO_REUSEADDR：刚关掉一个实例时端口还在 TIME_WAIT，不设这个会误判"被占用"
    #   而顺延到下一个端口，浏览器却还开着旧地址 —— 表现就是 ERR_CONNECTION_REFUSED。
    for port in range(start, start + tries):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(('127.0.0.1', port))
            return port
        except OSError:
            continue
        finally:
            s.close()
    raise SystemExit('从 %d 开始找不到空闲端口' % start)


def _check_vendor():
    need = [
        os.path.join(VIEWER, 'vendor', 'three@0.160.0', 'build', 'three.module.js'),
        os.path.join(VIEWER, 'vendor', 'three@0.160.0', 'examples', 'jsm'),
        os.path.join(VIEWER, 'vendor', 'occt-import-js@0.0.23', 'occt-import-js.js'),
    ]
    return [p for p in need if not os.path.exists(p)]


def main():
    ap = argparse.ArgumentParser(
        description='3D 模型查看器（浏览器里看 STEP / STL，可拖动旋转）')
    ap.add_argument('model', nargs='?', help='启动时顺带打开的模型文件')
    ap.add_argument('--port', type=int, default=8765, help='起始端口（被占用会往后找）')
    ap.add_argument('--no-open', action='store_true', help='不自动打开浏览器')
    ap.add_argument('--offline', action='store_true',
                    help='three.js / occt-import-js 从 view3d/vendor/ 取，不联网')
    ap.add_argument('--idle', type=int, default=1800,
                    help='页面闲置多少秒后自动退出（0 = 不退出）')
    a = ap.parse_args()

    if a.model:
        path = os.path.abspath(a.model)
        if not os.path.isfile(path):
            print('文件不存在：%s' % path)
            return 2
        Handler.models.append((os.path.basename(path), path))

    if a.offline:
        Handler.three_base = THREE_VENDOR
        Handler.occt_src = OCCT_VENDOR
        missing = _check_vendor()
        if missing:
            print('离线模式缺少：')
            for p in missing:
                print('  ' + os.path.relpath(p, HERE))
            print('缺库时页面会报"没加载成功"，补上再启动即可。')

    port = _free_port(a.port)
    httpd = ThreadingHTTPServer(('127.0.0.1', port),
                                partial(Handler, directory=VIEWER))
    httpd.daemon_threads = True
    Handler.last_hit = time.time()

    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    url = 'http://127.0.0.1:%d/index.html' % port
    print('3D 查看器：%s' % url)
    if Handler.models:
        print('预载：%s' % Handler.models[0][0])
    print('页面闲置 %d 秒后自动退出，Ctrl+C 立刻退出。' % a.idle)

    if not a.no_open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        while True:
            time.sleep(1)
            if a.idle and time.time() - Handler.last_hit > a.idle:
                print('页面闲置超时，退出。')
                break
    except KeyboardInterrupt:
        print('\n已退出。')
    finally:
        httpd.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
