"""Mock Vicon — 给没有动捕硬件时用的替身

直接 monkey-patch 掉 vicon_dssdk.ViconDataStream.Client，让上层代码
（ViconSource / Autopilot）在完全没有 Vicon 主机的情况下也能跑。

闭环模式：FakeViconDataStream 读外部状态源（通常是 MockRDK），
让无人机飞起来的时候 Vicon 数据也跟着动 —— 实现真正的闭环仿真。

用法（配合 MockRDK）::

    install_mock_vicon(rdk_state_fn=lambda: rdk.state)
    src = ViconSource()   # 连上的是 Mock
    src.start()
"""
from __future__ import annotations

import math
import random
import threading
import time
from typing import Any, Callable, Optional


def install_mock_vicon(rdk_state_fn: Optional[Callable[[], dict]] = None,
                       drone_y0: float = 0.0,
                       target_y0: float = 0.0,
                       arena=None) -> None:
    """安装 mock Vicon SDK，让后续 `from vicon_dssdk import ViconDataStream` 拿到替身。

    :param rdk_state_fn: 可调用，返回 dict 含 x/y/z/yaw_deg；None 时用内部 PD 仿真。
    :param drone_y0: 无人机初始 yaw
    :param target_y0: 目标初始 yaw
    :param arena: ArenaManager，可选；给狗 wander 做边界 clamp
    """
    import sys
    from types import ModuleType

    # 先干掉可能缓存的 vicon_dssdk 模块
    for mod_name in list(sys.modules.keys()):
        if mod_name.startswith("vicon_dssdk"):
            sys.modules.pop(mod_name)

    FakeViconDataStream._rdk_state_fn = rdk_state_fn
    FakeViconDataStream._drone_y0 = drone_y0
    FakeViconDataStream._target_y0 = target_y0
    FakeViconDataStream._arena = arena

    pkg = ModuleType("vicon_dssdk")
    pkg.__path__ = []  # type: ignore[attr-defined]

    # 原 SDK 结构：vicon_dssdk.ViconDataStream.Client
    vs_mod = ModuleType("vicon_dssdk.ViconDataStream")
    vs_mod.Client = FakeViconDataStream.Client
    pkg.ViconDataStream = vs_mod

    sys.modules["vicon_dssdk"] = pkg
    sys.modules["vicon_dssdk.ViconDataStream"] = vs_mod

    # 其他子模块也伪造一下，防止 import _CoreClient.pyd 时报错
    for sub in ("CoreClient", "CoreClient3", "ViconDataStreamSDK_CPP",
                "_CoreClient", "_CoreClient3", "Documentation", "__init__"):
        full = f"vicon_dssdk.{sub}"
        sub_mod = ModuleType(full)
        sys.modules[full] = sub_mod


class FakeViconDataStream:
    """最小替身：Client.Connect / GetFrame / GetSubjectNames / ..."""

    # 外部状态注入点 —— install_mock_vicon 设置
    _rdk_state_fn: Optional[Callable[[], dict]] = None
    _drone_y0: float = 0.0
    _target_y0: float = 0.0
    _arena = None   # ArenaManager，可选，给狗 wander 做边界 clamp

    class Client:
        def __init__(self) -> None:
            self._connected = False
            self._frame_count = 0
            self._t0 = 0.0
            self._lock = threading.Lock()
            # 内部状态（无外部 rdk_state_fn 时的 PD 仿真）
            self._drone = {"x_m": -1.6, "y_m": 0.0, "z_m": 0.3, "yaw_deg": 0.0}
            self._target = {"x_m": 1.8, "y_m": 0.0, "z_m": 0.35, "yaw_deg": 0.0}
            self._target_wander = 0.0

        def SetConnectionTimeout(self, ms: int) -> None:
            pass

        def Connect(self, addr: str) -> None:
            self._connected = True
            self._t0 = time.monotonic()

        def IsConnected(self) -> bool:
            return self._connected

        def EnableSegmentData(self) -> None:
            pass

        def GetFrameRate(self) -> float:
            return 100.0

        def GetSubjectNames(self) -> tuple:
            return ("AeroCopilot", "Dog")

        def GetSubjectRootSegmentName(self, subject: str) -> str:
            return subject

        def GetFrameNumber(self) -> int:
            return self._frame_count

        def GetFrame(self) -> bool:
            # 节流到 100Hz
            with self._lock:
                dt = time.monotonic() - self._t0
                if dt < 0.01:
                    time.sleep(0.01 - dt)
                self._t0 = time.monotonic()
                self._frame_count += 1

                rdk_state = FakeViconDataStream._rdk_state_fn

                if rdk_state is not None:
                    # ── 闭环模式：直接读外部（MockRDK）动力学状态 ──
                    try:
                        st = rdk_state()
                        if st:
                            self._drone["x_m"] = st.get("x", self._drone["x_m"])
                            self._drone["y_m"] = st.get("y", self._drone["y_m"])
                            self._drone["z_m"] = st.get("z", self._drone["z_m"])
                            self._drone["yaw_deg"] = st.get("yaw_deg", self._drone["yaw_deg"])
                    except Exception:
                        pass

                # 目标：随机游走（模拟狗）
                self._target_wander += 0.01
                wander_x = math.sin(self._target_wander * 0.5) * 0.05 + random.uniform(-0.02, 0.02)
                wander_y = math.cos(self._target_wander * 0.4) * 0.05 + random.uniform(-0.02, 0.02)
                self._target["x_m"] += wander_x
                self._target["y_m"] += wander_y
                self._target["yaw_deg"] = math.degrees(math.atan2(wander_y, wander_x + 1e-9))

                # Arena clamp —— 狗不能跑出相机视野
                arena = FakeViconDataStream._arena
                if arena is not None:
                    nx, ny, nz, _ = arena.clamp_position(
                        self._target["x_m"], self._target["y_m"], self._target["z_m"])
                    self._target["x_m"], self._target["y_m"], self._target["z_m"] = nx, ny, nz

            return True

        # ── Segment API（以米为单位的刚体 → 返回 mm + quat） ──

        def GetSegmentGlobalTranslation(self, subject: str, segment: str):
            if subject == "AeroCopilot":
                s = self._drone
            elif subject == "Dog":
                s = self._target
            else:
                s = self._drone
            mm = (s["x_m"] * 1000, s["y_m"] * 1000, s["z_m"] * 1000)
            return mm, False

        def GetSegmentGlobalRotationQuaternion(self, subject: str, segment: str):
            if subject == "AeroCopilot":
                yaw = math.radians(self._drone["yaw_deg"])
            elif subject == "Dog":
                yaw = math.radians(self._target["yaw_deg"])
            else:
                yaw = 0.0
            # ZYX 欧拉角只给 yaw → quat(w,0,0,z)
            w = math.cos(yaw / 2)
            z = math.sin(yaw / 2)
            return (w, 0.0, 0.0, z), False
