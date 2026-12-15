#!/usr/bin/env python3
"""本地预览网页版 rmc（不装任何依赖）。

    python tools/rmc/web/serve.py --port 8000
    # 浏览器打开 http://localhost:8000/?demo=1（演示模式，不需要硬件）

为什么不用 `python -m http.server`：Windows 注册表常把 .js 映射成 text/plain，
浏览器会以“模块 MIME 类型不对”拒绝加载 ES module。这里显式注册 MIME。
"""

from __future__ import annotations

import argparse
import http.server
import mimetypes
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent


class Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {
        **http.server.SimpleHTTPRequestHandler.extensions_map,
        ".js": "text/javascript",
        ".mjs": "text/javascript",
        ".json": "application/json",
        ".css": "text/css",
        ".svg": "image/svg+xml",
        ".html": "text/html; charset=utf-8",
    }

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


def main() -> int:
    parser = argparse.ArgumentParser(description="预览网页版 rmc")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--root", default=str(ROOT))
    args = parser.parse_args()

    mimetypes.add_type("text/javascript", ".js")
    mimetypes.add_type("text/javascript", ".mjs")
    os.chdir(args.root)
    with http.server.ThreadingHTTPServer((args.host, args.port), Handler) as server:
        print(f"serving {args.root} on http://{args.host}:{args.port}/  (demo: /?demo=1)")
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("\nbye")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
