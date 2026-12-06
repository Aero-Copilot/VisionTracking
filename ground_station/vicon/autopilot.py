"""Autopilot — 自动跟随 P 控制器

从 ViconSource 读双刚体位姿，每 cycle_ms 计算一次 TURN / FORWARD / ASCEND / DESCEND，
按 COMMAND_RATE_LIMIT 节流后通过 OnboardLink 下发。边转边飞，无论多远都能追。

用法::

    autopilot = Autopilot(source, link)
    autopilot.start()
    autopilot.enable(target_z=1.5, cycle_ms=10)   # 开启跟随
    autopilot.disable()                            # 关闭
"""
from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable, Dict, Optional


def normalize_yaw(d: float) -> float:
    d = d % 360
    return d - 360 if d > 180 else d


class Autopilot:
    """连续闭环跟随 —— 偏航 + 距离 + 高度 三条 P 环并行。"""

    # 控制参数（与 vicon_control_web.py 保持一致）
    YAW_KP = 2.0               # °/s per ° yaw_err
    DIST_KP = 1.5              # m/s per m
    Z_KP = 2.0                 # m/s per m
    TURN_RATE_MAX = 90.0       # °/s
    FLIGHT_SPEED_MAX = 2.0     # m/s
    COMMAND_RATE_LIMIT = 0.06  # 指令发送节流 s (~16.7Hz)

    XY_STOP_THRESHOLD = 0.05   # m
    ALT_THRESHOLD = 0.05       # m

    def __init__(self, source, link, log_fn: Optional[Callable] = None, arena=None) -> None:
        self.source = source   # ViconSource（有 .latest / .snapshot()）
        self.link = link       # OnboardLink（有 .send_task()）
        self.arena = arena     # ArenaManager（有 .clamp_distance / .set_target_z）
        self._log = log_fn or (lambda level, msg: None)

        # 公共状态（供 HTTP API 读）
        self._state_lock = threading.Lock()
        self.enabled: bool = False
        self.target_z: float = 1.5
        self.cycle_ms: int = 1
        self.cycle_count: int = 0
        self.drone_dist: float = 0.0
        self.yaw_err: float = 0.0
        self.last_decision: str = ""
        self.last_action: str = ""
        # 诊断
        self.yaw_rate: float = 0.0
        self.forward_speed: float = 0.0
        self.z_speed: float = 0.0
        self.dz: float = 0.0

        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # ── 生命周期 ──

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._run, daemon=True, name="autopilot")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def enable(self, target_z: float = 1.5, cycle_ms: int = 1) -> None:
        with self._state_lock:
            self.enabled = True
            self.target_z = target_z
            self.cycle_ms = max(1, int(cycle_ms))
            self.cycle_count = 0
        self._log("INFO", f"▶ 自动飞行 z={target_z}m cycle={cycle_ms}ms")

    def disable(self) -> None:
        with self._state_lock:
            self.enabled = False
        self._log("INFO", "⏹ 自动飞行停止")

    def snapshot(self) -> Dict[str, Any]:
        with self._state_lock:
            return {
                "enabled": self.enabled,
                "target_z": self.target_z,
                "cycle_ms": self.cycle_ms,
                "cycle_count": self.cycle_count,
                "drone_dist": round(self.drone_dist, 3),
                "yaw_err": round(self.yaw_err, 2),
                "last_action": self.last_action,
                "last_decision": self.last_decision,
                "yaw_rate": round(self.yaw_rate, 1),
                "forward_speed": round(self.forward_speed, 2),
                "z_speed": round(self.z_speed, 2),
                "dz": round(self.dz, 3),
            }

    # ── 主循环 ──

    def _run(self) -> None:
        last_send_t = 0.0
        while not self._stop.is_set():
            with self._state_lock:
                enabled = self.enabled
                cycle_ms = self.cycle_ms
                target_z = self.target_z
            if not enabled:
                time.sleep(0.2)
                continue

            cycle_s = cycle_ms / 1000.0
            t0 = time.monotonic()

            snap = self.source.snapshot() if hasattr(self.source, "snapshot") else {}
            drone = snap.get("drone") or self.source.latest.get("drone")  # type: ignore[union-attr]
            target = snap.get("target") or self.source.latest.get("target")  # type: ignore[union-attr]
            if drone is None or target is None:
                time.sleep(0.05)
                continue

            # 目标向量
            dx = target["x_m"] - drone["x_m"]
            dy = target["y_m"] - drone["y_m"]
            dz = target_z - drone["z_m"]
            dist_xy = math.hypot(dx, dy)
            desired_yaw = math.degrees(math.atan2(dy, dx))
            yaw_err = normalize_yaw(desired_yaw - drone["yaw_deg"])

            # P 环
            yaw_rate = self.YAW_KP * yaw_err
            yaw_rate = max(-self.TURN_RATE_MAX, min(self.TURN_RATE_MAX, yaw_rate))

            forward_speed = self.DIST_KP * dist_xy
            forward_speed = min(self.FLIGHT_SPEED_MAX, forward_speed)

            z_speed = self.Z_KP * dz
            z_speed = max(-1.5, min(1.5, z_speed))

            # 节流 + 发送
            now = time.monotonic()
            sent_this_tick = ""
            if now - last_send_t >= self.COMMAND_RATE_LIMIT:
                last_send_t = now
                cmds: list = []

                # TURN
                if abs(yaw_rate) > 0.5:
                    ang = round(yaw_rate * self.COMMAND_RATE_LIMIT, 1)
                    ang = max(-30.0, min(30.0, ang))
                    cmds.append(("TURN", {"angle_deg": ang},
                                 f"yaw_err {yaw_err:+.1f}° → TURN {ang:+.1f}°"))

                # FORWARD — 边转边飞 + arena clamp
                if dist_xy > self.XY_STOP_THRESHOLD and forward_speed > 0.05:
                    fwd_dist = round(forward_speed * self.COMMAND_RATE_LIMIT, 3)
                    fwd_dist = min(fwd_dist, 0.5)
                    if self.arena is not None:
                        # 沿当前 yaw 方向截断到 arena 边界
                        clamped = self.arena.clamp_distance(
                            drone["x_m"], drone["y_m"], fwd_dist, drone["yaw_deg"])
                        fwd_dist = clamped
                    if fwd_dist > 0.001:
                        cmds.append(("FORWARD", {"distance_m": fwd_dist},
                                     f"dist {dist_xy:.2f}m → FWD {fwd_dist:.3f}m @{forward_speed:.2f}m/s"))

                # ASCEND / DESCEND — arena clamp 高度
                if abs(dz) > self.ALT_THRESHOLD and abs(z_speed) > 0.05:
                    h = round(drone["z_m"] + z_speed * self.COMMAND_RATE_LIMIT, 2)
                    if self.arena is not None:
                        h = self.arena.set_target_z(h)
                    if dz > 0:
                        cmds.append(("ASCEND", {"height_m": max(0.3, h)}, f"dz {dz:+.2f}m → ASCEND"))
                    else:
                        cmds.append(("DESCEND", {"height_m": max(0.2, h)}, f"dz {dz:+.2f}m → DESCEND"))

                # STOP
                if not cmds:
                    cmds.append(("STOP", {}, f"到位 dist_xy={dist_xy:.3f}m dz={dz:+.3f}m"))

                for cmd, params, reason in cmds:
                    self.link.send_task(cmd, params, source_text=f"auto:{reason}")
                    sent_this_tick = cmd

                with self._state_lock:
                    self.last_action = cmds[0][0]
                    self.last_decision = reason
                    self.cycle_count += 1
                    self.drone_dist = round(dist_xy, 3)
                    self.yaw_err = round(yaw_err, 2)
                    self.yaw_rate = round(yaw_rate, 1)
                    self.forward_speed = round(forward_speed, 2)
                    self.z_speed = round(z_speed, 2)
                    self.dz = round(dz, 3)

            remain = cycle_s - (time.monotonic() - t0)
            if remain > 0:
                time.sleep(remain)
