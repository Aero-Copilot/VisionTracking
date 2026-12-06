"""Vicon 控制中心 — 主入口

本地 Mock 闭环（无 Vicon / 无机载硬件也能跑）::

    python vicon_control_web.py --mock

连接真硬件::

    set VICON_HOST=192.168.10.1
    set ONBOARD_HOST=10.42.0.1
    python vicon_control_web.py

环境变量:
  VICON_HOST / VICON_PORT  Vicon 主机 (默认 192.168.10.1:801)
  ONBOARD_HOST / ONBOARD_PORT  机载 RDK (默认 10.42.0.1:9527)
  HTTP_PORT  Web 端口 (默认 8765)
  GS_ID  地面站标识 (默认 PC_VICON_CTRL_01)
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
import time

# 项目根目录 → 让 `ground_station.*` 可 import
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from ground_station.vicon import (  # noqa: E402
    ViconSource, OnboardLink, Autopilot, install_mock_vicon, ArenaManager,
)
from ground_station.vicon.mock_rdk import MockRDK  # noqa: E402
from ground_station.web import ViconWebServer  # noqa: E402
from ground_station.vision.source import VisionSource  # noqa: E402


def _setup_paths() -> None:
    """若项目旁有 python310/，加到 PATH 让 vicon_dssdk 能 import。"""
    py310 = os.path.join(_HERE, "python310")
    if os.path.isdir(py310):
        os.environ["PATH"] = py310 + os.pathsep + os.environ.get("PATH", "")
        sys.path.insert(0, py310)
        try:
            os.add_dll_directory(py310)  # type: ignore[attr-defined]
        except Exception:
            pass


def main() -> None:
    ap = argparse.ArgumentParser(description="Vicon 控制中心")
    ap.add_argument("--mock", action="store_true",
                    help="Mock 模式：自动拉起 MockRDK + MockVicon，无需硬件")
    ap.add_argument("--vicon-host", default=os.environ.get("VICON_HOST", "192.168.10.1"))
    ap.add_argument("--vicon-port", type=int, default=int(os.environ.get("VICON_PORT", "801")))
    ap.add_argument("--onboard-host", default=os.environ.get("ONBOARD_HOST", "10.42.0.1"))
    ap.add_argument("--onboard-port", type=int, default=int(os.environ.get("ONBOARD_PORT", "9527")))
    ap.add_argument("--http-port", type=int, default=int(os.environ.get("HTTP_PORT", "8765")))
    args = ap.parse_args()

    _setup_paths()

    log = lambda lvl, msg: print(f"   [{lvl}] {msg}")

    # ── 0. Arena（运动区域管理器 — 基于 8 相机包围盒）──
    arena_json = os.path.join(_HERE, "arena.json")
    arena = ArenaManager(json_path=arena_json) if os.path.isfile(arena_json) else None

    print(f"\n{'='*60}")
    print(f"🖥️  Vicon AeroCopilot 控制中心")
    print(f"   Web   : http://localhost:{args.http_port}/")
    print(f"   Vicon : {args.vicon_host}:{args.vicon_port}")
    print(f"   机载  : {args.onboard_host}:{args.onboard_port}")

    if arena:
        snap = arena.snapshot()
        print(f"   区域  : X[{snap['x_min']}, {snap['x_max']}]  "
              f"Y[{snap['y_min']}, {snap['y_max']}]  Z[0, {snap['z_max']}]  "
              f"(收缩 {snap['shrink_half_m']*2}m 高 {snap['height_m']}m)")
    else:
        print(f"   区域  : ⚠️  arena.json 不存在，跳过边界 clamp")

    # ── 1. Mock 模式 ──
    mock_rdk = None
    if args.mock:
        print(f"   🎭 Mock 模式：MockRDK + MockVicon 闭环")
        args.onboard_host = "127.0.0.1"
        args.onboard_port = 9527
        mock_rdk = MockRDK(host="127.0.0.1", port=args.onboard_port, arena=arena)
        mock_rdk.start()
        install_mock_vicon(rdk_state_fn=lambda: mock_rdk.state, arena=arena)

    # ── 2. ViconSource ──
    source = ViconSource(host=args.vicon_host, port=args.vicon_port)
    source.set_logger(log)
    source.start()

    # ── 2.5 VisionSource (大模型视觉追踪 GO2) ──
    vision = VisionSource(log_fn=log)
    vision.start()
    log("INFO", f"Vision {vision.cam.__class__.__name__} + {vision.detector.__class__.__name__} started")

    # ── 3. OnboardLink ──
    link = OnboardLink(host=args.onboard_host, port=args.onboard_port, log_fn=log)
    link.start()

    # ── 4. Autopilot（带 arena 边界 clamp）──
    autopilot = Autopilot(source, link, log_fn=log, arena=arena)
    autopilot.start()

    # ── 5. HTTP（带 arena API + vision）──
    server = ViconWebServer(source, link, autopilot, arena=arena, vision=vision)
    server.start(port=args.http_port)

    print(f"{'='*60}\n")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\n⏹  停止")
        autopilot.disable()
        server.stop()
        source.stop()
        link.stop()
        vision.stop()
        if mock_rdk:
            mock_rdk.stop()


if __name__ == "__main__":
    main()
