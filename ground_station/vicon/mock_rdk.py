"""MockRDK — 带动力学的假机载 TCP server

实现 NDJSON 协议（和 ground_station/models 契约一致），额外支持：
  - TURN / FORWARD / ASCEND / DESCEND / STOP 增量指令
  - 10ms 动力学线程推进位置和 yaw
  - 外部可读 .state dict（FakeViconDataStream 直接读它 → 闭环）

用法（配合 vicon_control_web.py --mock）::

    rdk = MockRDK(host="127.0.0.1", port=9527)
    rdk.start()
    install_mock_vicon(rdk_state_fn=lambda: rdk.state)
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time
from typing import Any, Callable, Dict, Optional


class MockRDK:
    """假机载 —— TCP server，带动力学，NDJSON 协议。"""

    PROTOCOL_VERSION = "1.0"

    def __init__(self, host: str = "127.0.0.1", port: int = 9527, arena=None) -> None:
        self.host = host
        self.port = int(port)
        self.arena = arena     # ArenaManager（可选，给动力学做边界 clamp）

        # 动力学状态（.state 对外只读快照）
        self._lock = threading.Lock()
        self.state: Dict[str, Any] = {
            "x": -1.62, "y": 0.007, "z": 0.3,
            "yaw_deg": 0.0,
            "vx": 0.0, "vy": 0.0,
            "forward_remaining": 0.0,     # m 待前飞
            "forward_yaw_deg": 0.0,       # 前飞时沿这个 yaw
            "phase": "IDLE",
            "battery": 85.0,
            "task_type": None,
            "target_z": None,
            "target_yaw_deg": None,
        }

        self._stop = threading.Event()
        self._sock: Optional[socket.socket] = None
        self._client: Optional[socket.socket] = None
        self._buf = b""
        self._seq = 0
        self._running = False

    # ── 生命周期 ──

    def start(self) -> None:
        self._running = True
        threading.Thread(target=self._serve_loop, daemon=True, name="rdk-serve").start()
        threading.Thread(target=self._dynamics_loop, daemon=True, name="rdk-dyn").start()
        threading.Thread(target=self._status_loop, daemon=True, name="rdk-status").start()

    def stop(self) -> None:
        self._running = False
        self._stop.set()
        if self._client:
            try: self._client.close()
            except OSError: pass
        if self._sock:
            try: self._sock.close()
            except OSError: pass

    # ── TCP server ──

    def _serve_loop(self) -> None:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((self.host, self.port))
            s.listen(1)
            self._sock = s
            print(f"   🎭 [MockRDK] 监听 {self.host}:{self.port}")
        except Exception as e:
            print(f"   [MockRDK] 启动失败: {e}"); return

        while self._running and not self._stop.is_set():
            try:
                s.settimeout(1.0)
                client, addr = s.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            if self._client:
                try: self._client.close()
                except OSError: pass
            self._client = client
            self._buf = b""
            print(f"   🎭 [MockRDK] 接受连接 {addr}")

            while self._running:
                try:
                    chunk = client.recv(4096)
                    if not chunk: break
                    self._buf += chunk
                    while b"\n" in self._buf:
                        line, self._buf = self._buf.split(b"\n", 1)
                        try:
                            msg = json.loads(line.decode("utf-8"))
                        except Exception:
                            continue
                        self._handle(msg)
                except socket.timeout:
                    continue
                except OSError:
                    break

            try: client.close()
            except OSError: pass
            self._client = None

    def _send(self, msg_type: str, task_id: int, payload: Dict[str, Any]) -> bool:
        c = self._client
        if c is None:
            return False
        self._seq += 1
        line = json.dumps({
            "protocol_version": self.PROTOCOL_VERSION,
            "msg_type": msg_type,
            "task_id": task_id,
            "seq": self._seq,
            "ts": int(time.time() * 1000),
            "payload": payload,
        }) + "\n"
        try:
            c.sendall(line.encode("utf-8"))
            return True
        except OSError:
            return False

    # ── 消息处理 ──

    def _handle(self, msg: Dict[str, Any]) -> None:
        t = msg.get("msg_type", "")
        task_id = msg.get("task_id", 0)
        payload = msg.get("payload", {})

        if t == "heartbeat":
            # 原样回 heartbeat_ack（带 token + gs_id）
            self._send("heartbeat_ack", task_id, {
                "token": payload.get("token", ""),
                "ground_station_id": payload.get("ground_station_id", ""),
                "heartbeat_seq": payload.get("heartbeat_seq", 0),
                "drone_id": "AeroCopilot",
                "battery": round(self.state["battery"], 1),
            })

        elif t == "task":
            self._send("ack", task_id, {"accepted": True, "code": 0})
            ttype = payload.get("task_type", "")
            params = payload.get("params", {})
            self._execute(ttype, params)

    def _execute(self, ttype: str, params: Dict[str, Any]) -> None:
        s = self.state
        with self._lock:
            if ttype == "TURN":
                ang = float(params.get("angle_deg", 0))
                s["yaw_deg"] += ang
                s["phase"] = "TURN"
                print(f"   📡 [MockRDK] TURN {ang:+.1f}°  → yaw={s['yaw_deg']:.1f}°")
            elif ttype == "FORWARD":
                d = float(params.get("distance_m", 0))
                yaw = math.radians(s["yaw_deg"])
                s["forward_remaining"] += d
                s["forward_yaw_deg"] = s["yaw_deg"]
                s["phase"] = "FORWARD"
                print(f"   📡 [MockRDK] FORWARD {d:.3f}m (沿 yaw={s['yaw_deg']:.1f}°)")
            elif ttype == "ASCEND":
                h = float(params.get("height_m", 1.0))
                s["target_z"] = h
                s["phase"] = "ASCEND"
                print(f"   📡 [MockRDK] ASCEND → {h}m")
            elif ttype == "DESCEND":
                h = float(params.get("height_m", 0.5))
                s["target_z"] = max(0.2, h)
                s["phase"] = "DESCEND"
                print(f"   📡 [MockRDK] DESCEND → {h}m")
            elif ttype == "STOP":
                s["forward_remaining"] = 0.0
                s["phase"] = "HOVER"
            elif ttype == "TAKEOFF":
                h = float(params.get("height_m", 1.2))
                s["target_z"] = h
                s["phase"] = "TAKEOFF"
            elif ttype == "LAND":
                s["target_z"] = 0.3
                s["phase"] = "LAND"

    # ── 动力学 ──

    def _dynamics_loop(self) -> None:
        """10ms 一步的点质量模型。"""
        dt = 0.01
        while self._running:
            with self._lock:
                s = self.state

                # yaw 平滑收敛（如果在 TURN phase）
                # 我们的 TURN 是增量式，直接加在 yaw_deg 上

                # FORWARD 消耗 remaining
                if s["forward_remaining"] > 0:
                    yaw_rad = math.radians(s["forward_yaw_deg"])
                    step = min(s["forward_remaining"], 2.0 * dt)  # 2 m/s max
                    s["x"] += math.cos(yaw_rad) * step
                    s["y"] += math.sin(yaw_rad) * step
                    s["forward_remaining"] -= step
                    if s["forward_remaining"] <= 0:
                        if s["phase"] == "FORWARD":
                            s["phase"] = "HOVER"

                # ASCEND / DESCEND 平滑
                tz = s.get("target_z")
                if tz is not None and abs(tz - s["z"]) > 0.01:
                    dz = tz - s["z"]
                    step = min(abs(dz), 1.5 * dt)
                    s["z"] += math.copysign(step, dz)
                    if abs(tz - s["z"]) < 0.02:
                        s["target_z"] = None
                        if s["phase"] in ("ASCEND", "DESCEND", "TAKEOFF", "LAND"):
                            s["phase"] = "HOVER"

                # battery 缓慢下降
                s["battery"] = max(5.0, s["battery"] - 0.0002)

                # Arena 边界 clamp —— 动力学推进完强制拉回
                if self.arena is not None:
                    nx, ny, nz, clamped = self.arena.clamp_position(s["x"], s["y"], s["z"])
                    if clamped:
                        s["x"], s["y"], s["z"] = nx, ny, nz
                        s["forward_remaining"] = 0.0  # 碰到壁停止前飞

            time.sleep(dt)

    def _status_loop(self) -> None:
        """5Hz status 上报。"""
        while self._running:
            s = self.state
            self._send("status", 0, {
                "state": 2,   # RUNNING
                "phase": s["phase"],
                "pose": {
                    "x": round(s["x"], 3),
                    "y": round(s["y"], 3),
                    "z": round(s["z"], 3),
                    "timestamp": int(time.time() * 1000),
                    "distance": round(s.get("forward_remaining", 0.0), 3),
                    "yaw_error": round(s["yaw_deg"], 1),
                },
                "battery": round(s["battery"], 1),
                "error_code": 0,
            })
            time.sleep(0.2)
