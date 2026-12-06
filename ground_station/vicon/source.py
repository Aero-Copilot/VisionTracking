"""ViconSource — Vicon 动捕 SDK 客户端

启动一个后台线程以 Vicon 原始帧率（通常 100Hz）拉帧，解析 AeroCopilot 和目标刚体
的 6DoF 数据，通过线程安全的 .latest 属性和 .history deque 暴露给上层。

用法::

    src = ViconSource(
        host="192.168.10.1", port=801,
        drone_name="AeroCopilot", target_name="Dog",
    )
    src.start()
    ... src.latest["drone"]["x_m"] ...

若 SDK 不可用或连不上，connected=False，latest 保持 None；mock_vicon 提供替身。
"""
from __future__ import annotations

import math
import os
import sys
import threading
import time
from collections import deque
from typing import Any, Deque, Dict, Optional

# ── 可选：如果项目旁有 python310/，加到 PATH 方便 vicon_dssdk import ──
_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.dirname(os.path.dirname(_HERE))
_PY310 = os.path.join(_REPO_ROOT, "python310")
if os.path.isdir(_PY310):
    os.environ["PATH"] = _PY310 + os.pathsep + os.environ.get("PATH", "")
    sys.path.insert(0, _PY310)
    try:
        os.add_dll_directory(_PY310)  # type: ignore[attr-defined]
    except Exception:
        pass


def _try_import_sdk():
    try:
        from vicon_dssdk import ViconDataStream  # type: ignore
        return ViconDataStream
    except Exception:
        return None


class ViconSource:
    """Vicon 客户端 — 单例线程拉帧，100Hz 更新 .latest。"""

    def __init__(
        self,
        host: str = "192.168.10.1",
        port: int = 801,
        drone_name: str = "AeroCopilot",
        target_name: str = "Dog",
        history_len: int = 300,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.drone_name = drone_name
        self.target_name = target_name

        # 公共只读视图（线程安全，_lock 保护）
        self._lock = threading.Lock()
        self.connected: bool = False
        self.hz: float = 0.0
        self.subjects: list = []
        self.latest: Dict[str, Any] = {"drone": None, "target": None}
        self.history: Deque[Dict[str, float]] = deque(maxlen=history_len)

        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._log_fn = lambda level, msg: None  # 可外部替换

    def set_logger(self, log_fn):
        self._log_fn = log_fn

    def _log(self, level: str, msg: str) -> None:
        self._log_fn(level, msg)

    # ── 生命周期 ──

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._pull_loop, daemon=True, name="vicon-pull")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    # ── 内部拉帧循环 ──

    def _pull_loop(self) -> None:
        ViconDataStream = _try_import_sdk()
        if ViconDataStream is None:
            self._log("ERR", "vicon_dssdk 未安装或 python310/ 不存在")
            return

        client = ViconDataStream.Client()
        client.SetConnectionTimeout(5000)
        try:
            client.Connect(f"{self.host}:{self.port}")
        except Exception as e:
            self._log("ERR", f"Vicon Connect 异常: {e}")
            return

        t0 = time.monotonic()
        while not client.IsConnected() and time.monotonic() - t0 < 10:
            time.sleep(0.2)
        if not client.IsConnected():
            self._log("ERR", "Vicon 连不上")
            return

        client.EnableSegmentData()
        self._log("OK", f"Vicon 连上 {self.host}:{self.port}")

        t0 = time.monotonic()
        got = False
        while not got and time.monotonic() - t0 < 5:
            got = client.GetFrame()
            time.sleep(0.02)

        try:
            hz = float(client.GetFrameRate())
        except Exception:
            hz = 0.0
        try:
            subs = list(client.GetSubjectNames())
        except Exception:
            subs = []

        with self._lock:
            self.connected = True
            self.hz = hz
            self.subjects = subs
        self._log("INFO", f"Vicon {hz} Hz  subjects={subs}")

        while not self._stop.is_set():
            if not client.GetFrame():
                continue
            drone = self._extract(client, self.drone_name)
            target = self._extract(client, self.target_name)
            now_ms = time.time() * 1000
            with self._lock:
                # drone
                if drone is not None:
                    drone["stale_ms"] = 0
                    self.latest["drone"] = drone
                    self.history.append({
                        "x": drone["x_m"], "y": drone["y_m"], "z": drone["z_m"],
                        "ts": drone["ts_ms"],
                    })
                elif self.latest.get("drone"):
                    # subject 暂时消失，保留上一帧但标 stale
                    last = self.latest["drone"]
                    last["stale_ms"] = int(now_ms - last.get("ts_ms", now_ms))
                    last["occluded"] = True
                # target
                if target is not None:
                    target["stale_ms"] = 0
                    self.latest["target"] = target
                elif self.latest.get("target"):
                    last = self.latest["target"]
                    last["stale_ms"] = int(now_ms - last.get("ts_ms", now_ms))
                    last["occluded"] = True

    # ── 帧解析 ──

    @staticmethod
    def _extract(client, name: str) -> Optional[Dict[str, Any]]:
        try:
            names = list(client.GetSubjectNames())
            if name not in names:
                return None
            root = client.GetSubjectRootSegmentName(name)
            tv, to = client.GetSegmentGlobalTranslation(name, root)
            rv, ro = client.GetSegmentGlobalRotationQuaternion(name, root)
        except Exception:
            return None
        tx, ty, tz = tv
        rw, rx, ry, rz = rv
        # 四元数 → yaw（ZYX 欧拉角，绕 Z）
        yaw = math.degrees(math.atan2(2.0 * (rw * rz + rx * ry),
                                      1.0 - 2.0 * (ry * ry + rz * rz)))
        return {
            "name": name,
            "x_m": round(tx / 1000.0, 4),
            "y_m": round(ty / 1000.0, 4),
            "z_m": round(tz / 1000.0, 4),
            "yaw_deg": round(yaw, 2),
            "quat_wxyz": [round(rw, 6), round(rx, 6), round(ry, 6), round(rz, 6)],
            "occluded": bool(to),
            "ts_ms": int(time.time() * 1000),
            "frame": client.GetFrameNumber(),
        }

    def snapshot(self) -> Dict[str, Any]:
        """原子快照，供 HTTP API 读取。"""
        with self._lock:
            return {
                "connected": self.connected,
                "hz": self.hz,
                "subjects": list(self.subjects),
                "drone": self.latest["drone"],
                "target": self.latest["target"],
                "history": list(self.history),
            }
