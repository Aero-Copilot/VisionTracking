"""OnboardLink — 高频 TCP 客户端（给 Vicon 跟随用）

和 ground_station/comm.py 的区别：
  - 不等 ack 就连续发（CommLink 是 sendTask → 等 ack 300ms × 3 次重发）
  - keepalive 心跳带 token + ground_station_id，机载收到后原样回 heartbeat_ack
  - 有 RTT 测量 + watchdog 超时自动重连
  - send_task() 立即返回，不阻塞

这是为"高频位置环"设计的链路；单任务场景用 comm.CommLink。
"""
from __future__ import annotations

import json
import os
import socket
import threading
import time
from typing import Any, Callable, Dict, Optional


class OnboardLink:
    """高频 TCP 客户端 —— 不等 ack，持续发指令 + 1Hz 可识别心跳。"""

    HEARTBEAT_INTERVAL = 1.0    # s
    HEARTBEAT_TIMEOUT = 3.0     # s
    PROTOCOL_VERSION = "1.0"

    def __init__(
        self,
        host: str,
        port: int = 9527,
        ground_station_id: Optional[str] = None,
        log_fn: Optional[Callable[[str, str], None]] = None,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.gs_id = ground_station_id or os.environ.get("GS_ID", "PC_VICON_CTRL_01")
        self._log = log_fn or (lambda level, msg: None)

        self.sock: Optional[socket.socket] = None
        self.seq: int = 0
        self.task_id: int = 1000
        self.online: bool = False
        self._lock = threading.Lock()
        self._buf = b""

        # 心跳状态
        self._hb_seq = 0
        self._last_hb_sent = 0.0
        self._last_hb_ack = 0.0
        self._hb_token: Optional[str] = None
        self._rtt_ms: float = -1.0

        # 遥测缓存（机载 status → 本地更新）
        self.telemetry: Dict[str, Any] = {}
        self.last_error: str = ""

        self._threads: list = []
        self._started = False

    # ── 生命周期 ──

    def start(self) -> None:
        if self._started:
            return
        self._started = True
        threading.Thread(target=self._connect_loop, daemon=True, name="link-conn").start()
        threading.Thread(target=self._watchdog_loop, daemon=True, name="link-watchdog").start()

    def stop(self) -> None:
        self._started = False
        with self._lock:
            s = self.sock
            self.sock = None
        if s:
            try:
                s.close()
            except OSError:
                pass

    def snapshot(self) -> Dict[str, Any]:
        return {
            "online": self.online,
            "target": f"{self.host}:{self.port}",
            "telemetry": dict(self.telemetry),
            "last_error": self.last_error,
            "rtt_ms": round(self._rtt_ms, 1),
            "ground_station_id": self.gs_id,
        }

    # ── 发送 ──

    def _send(self, msg_type: str, task_id: int, payload: Dict[str, Any]) -> bool:
        with self._lock:
            s = self.sock
            if s is None or not self.online:
                return False
            self.seq += 1
            seq = self.seq
        line = json.dumps({
            "protocol_version": self.PROTOCOL_VERSION,
            "msg_type": msg_type,
            "task_id": task_id,
            "seq": seq,
            "ts": int(time.time() * 1000),
            "payload": payload,
        }) + "\n"
        try:
            s.sendall(line.encode("utf-8"))
            return True
        except OSError:
            self.online = False
            return False

    def send_task(self, task_type: str, params: Dict[str, Any], source_text: str = "") -> Dict[str, Any]:
        """下发指令，立即返回 entry（不阻塞等 ack）。"""
        self.task_id += 1
        payload: Dict[str, Any] = {"task_type": task_type, "params": params, "confirmed": True}
        if source_text:
            payload["source_text"] = source_text
        ok = self._send("task", self.task_id, payload)
        entry = {
            "ts_ms": int(time.time() * 1000),
            "task_id": self.task_id,
            "task_type": task_type,
            "params": params,
            "ok": ok,
            "online": self.online,
        }
        return entry

    # ── 内部线程 ──

    def _connect_loop(self) -> None:
        while True:
            if self.online and self.sock is not None:
                time.sleep(3)
                continue
            try:
                s = socket.socket()
                s.settimeout(3.0)
                s.connect((self.host, self.port))
                s.setblocking(False)
                with self._lock:
                    self.sock = s
                s.settimeout(None)
                self.online = True
                self._last_hb_sent = self._last_hb_ack = time.monotonic()
                self.last_error = ""
                self._log("OK", f"机载连上 {self.host}:{self.port}")

                # 启动收包 + 心跳
                threading.Thread(target=self._recv_loop, daemon=True, name="link-recv").start()
                threading.Thread(target=self._heartbeat_loop, daemon=True, name="link-hb").start()

            except Exception as e:
                self.online = False
                err = str(e)[:80]
                if err != self.last_error:
                    self.last_error = err
                    self._log("WARN", f"连机载失败: {err}")
                time.sleep(5)

    def _recv_loop(self) -> None:
        while self.online:
            if self.sock is None:
                time.sleep(0.2)
                continue
            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    self.online = False
                    time.sleep(0.5)
                    continue
                self._buf += chunk
                while b"\n" in self._buf:
                    line, self._buf = self._buf.split(b"\n", 1)
                    try:
                        msg = json.loads(line.decode("utf-8"))
                    except Exception:
                        continue
                    self._on_msg(msg)
            except BlockingIOError:
                time.sleep(0.05)
            except OSError:
                self.online = False
                time.sleep(0.5)

    def _on_msg(self, msg: Dict[str, Any]) -> None:
        t = msg.get("msg_type", "")
        p = msg.get("payload", {})

        if t == "heartbeat_ack":
            rtt = (time.monotonic() - self._last_hb_sent) * 1000
            self._rtt_ms = round(rtt, 1)
            self._last_hb_ack = time.monotonic()

        elif t == "status":
            pose = p.get("pose", {})
            self.telemetry = {
                "state": p.get("state"),
                "phase": p.get("phase"),
                "battery": p.get("battery"),
                "x": pose.get("x"), "y": pose.get("y"),
                "z": pose.get("z"),
                "yaw_error": pose.get("yaw_error"),
                "distance": pose.get("distance"),
            }

    def _heartbeat_loop(self) -> None:
        while self.online:
            self._hb_seq += 1
            self._hb_token = f"{self.gs_id}:{int(time.time() * 1000)}:{self._hb_seq}"
            payload = {
                "state": "IDLE",
                "protocol_version": self.PROTOCOL_VERSION,
                "ground_station_id": self.gs_id,
                "heartbeat_seq": self._hb_seq,
                "token": self._hb_token,
            }
            self._send("heartbeat", self._hb_seq, payload)
            self._last_hb_sent = time.monotonic()
            time.sleep(self.HEARTBEAT_INTERVAL)

    def _watchdog_loop(self) -> None:
        while True:
            time.sleep(1.0)
            if self.online and self._last_hb_sent > 0:
                now = time.monotonic()
                since_ack = now - self._last_hb_ack if self._last_hb_ack > 0 else 99.0
                since_sent = now - self._last_hb_sent
                if since_sent > self.HEARTBEAT_TIMEOUT and since_ack > self.HEARTBEAT_TIMEOUT:
                    self._log("WARN", f"心跳超时 → 触发重连")
                    self.online = False
