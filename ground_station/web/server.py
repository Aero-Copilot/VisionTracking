"""Web 服务端 — HTTP API + 静态前端

把 ViconSource / OnboardLink / Autopilot / ArenaManager 串起来对外暴露：
  GET  /api/state           一帧快照（Vicon + Link + Auto + Arena）
  POST /api/cmd             手动指令下发
  POST /api/auto/toggle     开启/关闭自动跟随
  GET  /api/arena           读运动区域
  POST /api/arena           调节 shrink_half_m / height_m
  GET  /                    → vicon_web3d.html
  GET  /static/*            → 前端 lib（Three.js）

用法::

    server = ViconWebServer(source, link, autopilot, arena)
    server.start(port=8765)
"""
from __future__ import annotations

import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional


class ViconWebServer:
    """HTTP 服务端，把四个子系统串起来对外暴露。"""

    def __init__(self, source, link, autopilot, arena=None, vision=None,
                 static_dir: Optional[str] = None, html_path: Optional[str] = None) -> None:
        self.source = source       # ViconSource
        self.link = link
        self.autopilot = autopilot
        self.arena = arena
        self.vision = vision       # VisionSource（大模型视觉追踪）

        # 前端资源定位（相对仓库根目录）
        repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self.static_dir = static_dir or os.path.join(repo_root, "web", "lib")
        self.html_path = html_path or os.path.join(repo_root, "web", "vicon_web3d.html")

        # 状态（指令历史 + log）
        self._lock = threading.Lock()
        self.tasks: list = []
        self.logs: list = []   # [{"ts","level","msg"}]

        self._server: Optional[ThreadingHTTPServer] = None

    def log(self, level: str, msg: str) -> None:
        with self._lock:
            self.logs.append({"ts": int(__import__("time").time() * 1000),
                              "level": level, "msg": msg})
            if len(self.logs) > 200:
                self.logs = self.logs[-200:]

    def start(self, port: int = 8765, host: str = "0.0.0.0") -> None:
        that = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass  # 静默

            def _send(self, obj, code: int = 200) -> None:
                body = json.dumps(obj, default=str, ensure_ascii=False).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)

            def _send_bytes(self, body: bytes, mime: str, code: int = 200) -> None:
                self.send_response(code)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    try:
                        html = open(that.html_path, "rb").read()
                        self._send_bytes(html, "text/html; charset=utf-8")
                    except FileNotFoundError:
                        self._send_bytes(b"<h1>Frontend missing: web/vicon_web3d.html</h1>",
                                         "text/html")
                elif self.path.startswith("/static/"):
                    fname = self.path[8:]
                    full = os.path.join(that.static_dir, fname)
                    try:
                        body = open(full, "rb").read()
                        mime = ("text/javascript" if fname.endswith(".js")
                                else "application/octet-stream")
                        self._send_bytes(body, mime)
                    except FileNotFoundError:
                        self.send_response(404); self.end_headers()
                elif self.path == "/api/state":
                    vicon_snap = that.source.snapshot() if hasattr(that.source, "snapshot") else {}
                    auto_snap = that.autopilot.snapshot() if that.autopilot else {}
                    snap: Dict[str, Any] = {
                        "vicon": vicon_snap,
                        "auto": auto_snap,
                        "link": that.link.snapshot() if hasattr(that.link, "snapshot") else {},
                        "arena": that.arena.snapshot() if that.arena else {},
                        "vision": that.vision.snapshot() if that.vision else {},
                    }
                    with that._lock:
                        snap["tasks"] = list(that.tasks[-100:])
                        snap["log"] = list(that.logs[-50:])
                    self._send(snap)
                elif self.path == "/api/arena":
                    if that.arena is None:
                        self._send({"error": "arena not installed"}, 400)
                        return
                    self._send(that.arena.snapshot())
                else:
                    self.send_response(404); self.end_headers()

            def do_POST(self):
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    raw = self.rfile.read(size) if size > 0 else b"{}"
                    body = json.loads(raw.decode("utf-8") or "{}")
                except Exception:
                    self._send({"error": "invalid json"}, 400)
                    return

                if self.path == "/api/cmd":
                    task_type = body.get("task_type")
                    params = body.get("params", {})
                    if not task_type:
                        self._send({"error": "task_type required"}, 400)
                        return
                    entry = that.link.send_task(task_type, params)
                    with that._lock:
                        that.tasks.append(entry)
                        if len(that.tasks) > 100:
                            that.tasks = that.tasks[-100:]
                    that.log("OK", f"发 {task_type} {params}")
                    self._send({"ok": entry["ok"], "task_id": entry["task_id"]})

                elif self.path == "/api/auto/toggle":
                    if that.autopilot is None:
                        self._send({"error": "autopilot not installed"}, 400)
                        return
                    if that.autopilot.enabled:
                        that.autopilot.disable()
                        self._send({"enabled": False})
                    else:
                        z = float(body.get("target_z", 1.5))
                        cms = int(body.get("cycle_ms", 1))
                        that.autopilot.enable(target_z=z, cycle_ms=cms)
                        self._send({"enabled": True, "target_z": z, "cycle_ms": cms})

                elif self.path == "/api/arena":
                    if that.arena is None:
                        self._send({"error": "arena not installed"}, 400)
                        return
                    changed = []
                    if "shrink_half_m" in body:
                        that.arena.set_shrink(body["shrink_half_m"])
                        changed.append(f"shrink={body['shrink_half_m']}")
                    if "height_m" in body:
                        that.arena.set_height(body["height_m"])
                        changed.append(f"height={body['height_m']}")
                    that.arena.save()
                    that.log("OK", f"Arena 调节: {', '.join(changed)}")
                    self._send(that.arena.snapshot())

                elif self.path == "/api/vision":
                    """把视觉检测结果作为 target 接入 autopilot（Vicon 断了也能飞）。"""
                    if that.vision is None:
                        self._send({"error": "vision not installed"}, 400)
                        return
                    v = that.vision.snapshot()
                    self._send(v)
                    # 自动把 vision.target 注入 vicon.target（如果 Vicon 没 target）
                    target = v.get("target")
                    if target and not that.source.latest.get("target"):
                        that.source.latest["target"] = target

                elif self.path == "/api/vision/promote":
                    """强制用视觉结果替换 Vicon target（调试用）。"""
                    if that.vision and that.source:
                        v = that.vision.snapshot()
                        target = v.get("target")
                        if target:
                            that.source.latest["target"] = target
                            self._send({"ok": True, "promoted": target})
                        else:
                            self._send({"ok": False, "reason": "vision.target empty"}, 404)
                    else:
                        self._send({"error": "vision/source missing"}, 400)

                else:
                    self._send({"error": "no such endpoint"}, 404)

        self._server = ThreadingHTTPServer((host, port), Handler)
        t = threading.Thread(target=self._server.serve_forever, daemon=True, name="http")
        t.start()
        self.log("OK", f"HTTP server started on {host}:{port}")

    def stop(self) -> None:
        if self._server:
            self._server.shutdown()
            self._server = None
