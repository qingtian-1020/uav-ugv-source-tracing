#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gateway.py -- 统一网页入口（默认 8765）。

这里刻意做得极薄：只发一份页面和平台注册表，不转发任何控制请求。
页面本身直接跨域访问各平台节点自己的端口（节点已带 CORS 头）。
少一层代理就少一个能挂的地方，而且任何一台节点挂了，
其余平台在页面上照样可以操作。
"""
import argparse
import json
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

CORS = {
    "Access-Control-Allow-Origin": "*",
    "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
    "Access-Control-Allow-Headers": "Content-Type",
}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True, help="包 share 目录（含 gui.html 与 config/）")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--config", default=None,
                    help="平台注册表，默认 <root>/config/platforms.json；v4 场景传 platforms_v4.json")
    args, _ = ap.parse_known_args(argv)
    root = Path(args.root)
    registry = Path(args.config or (root / "config/platforms.json")).read_bytes()

    def page():
        """每次请求现读 gui.html。

        以前是进程启动时读一次缓存住，改完页面必须重启整个 launch 才生效，
        而 8766-8768 三个平台节点是每请求读文件的 —— 同一个文件两套行为，
        调试时特别容易误判成"改了没生效"。29 KB 的读盘代价可以忽略。
        """
        return (root / "gui.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *unused):
            pass

        def reply(self, code, body, mime):
            self.send_response(code)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in CORS.items():
                self.send_header(k, v)
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_OPTIONS(self):
            self.reply(204, b"", "text/plain")

        def do_GET(self):
            path = urlsplit(self.path).path
            if path in ("/", "/index.html"):
                self.reply(200, page(), "text/html")
            elif path == "/api/registry":
                self.reply(200, registry, "application/json")
            else:
                payload = json.dumps({"error": "not found", "hint": "平台接口在各节点端口 8766/8767/8768"}).encode()
                self.reply(404, payload, "application/json")

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True
    print(f"CLICK_NAV_GATEWAY http://localhost:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
