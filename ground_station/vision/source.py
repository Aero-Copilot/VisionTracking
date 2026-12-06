"""
source.py — 视觉追踪主入口，和 ViconSource 接口一致

线程：
  grab_loop  — 15Hz 拉双目帧 + 深度 + 检测 + 3D 变换
  公共: .latest["target"] = {"x_m","y_m","z_m","yaw_deg","confidence",...}

用法::

    vs = VisionSource()
    vs.start()
    ... vs.latest["target"]["x_m"] ...  # 和 ViconSource 一样！

选择检测器:
  set VISION_DETECT_URL=http://your-server:port/detect  → 云端
  不设置 → MockDetector (无网络也能跑)
选择相机:
  set VISION_CAMERA=realSense | dualUSB | mock  → 默认 mock (无硬件也能跑)
"""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

import numpy as np

from .stereo import (
    StereoCamera, RealSenseStereo, DualUSBStereo, MockStereo,
    compute_depth, box_center_depth,
)
from .detector import make_detector
from .calibrate import load_calib, apply_transform, camera_pixel_to_3d


class VisionSource:
    """大模型视觉追踪 — 输出和 ViconSource 一样的接口。"""

    def __init__(self, calib_path: Optional[str] = None,
                 log_fn: Optional[Callable[[str, str], None]] = None) -> None:
        self._lock = threading.Lock()
        self.log = log_fn or (lambda lvl, msg: None)

        # 相机
        cam_type = os.environ.get("VISION_CAMERA", "mock").lower()
        if cam_type == "realsense":
            self.cam: StereoCamera = RealSenseStereo()
        elif cam_type == "dualusb":
            self.cam = DualUSBStereo()
        else:
            self.cam = MockStereo()

        # 检测器
        self.detector = make_detector()

        # 手眼标定 + 内参
        calib_p = calib_path or os.path.join(os.path.dirname(__file__), "calib.json")
        calib = load_calib(calib_p)
        self.R_vc = np.array(calib.get("R_vc", np.eye(3).tolist()))
        self.t_vc = np.array(calib.get("t_vc", [0.0, 0.0, 0.0]))
        self.intr = calib.get("camera_intr", self.cam.intr)

        # 公共状态
        self.connected: bool = False
        self.latest: Dict[str, Any] = {
            "target": None,   # GO2 的 6DoF
            "drone": None,    # 可选，视觉也追无人机
            "info": {"depth_ok": False, "detect_ok": False, "last_dt_ms": 0},
        }
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # ── 生命周期 ──

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        try:
            self.cam.open()
        except Exception as e:
            self.log("WARN", f"相机打不开: {e} — 继续跑 Mock")
            self.cam = MockStereo()
            self.cam.open()
        self._thread = threading.Thread(target=self._grab_loop, daemon=True, name="vision-grab")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self.cam.close()

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return dict(self.latest)

    # ── 主循环 ──

    def _grab_loop(self) -> None:
        frame_dt_ms = 0.0
        while not self._stop.is_set():
            t0 = time.monotonic()
            pair = self.cam.grab()
            if pair is None:
                time.sleep(0.05); continue
            left_bgr, right_or_depth = pair

            # ── 深度 ──
            depth_map: Optional[np.ndarray] = None
            depth_ok = False
            if isinstance(right_or_depth, np.ndarray) and right_or_depth.ndim == 2:
                # RealSense 直接给 depth
                depth_map = right_or_depth.astype(np.float32) / 1000.0
                depth_ok = True
            else:
                # 双目 → StereoSGBM
                depth_map = compute_depth(left_bgr, right_or_depth,
                                          baseline_m=self.intr.get("baseline_m", 0.05),
                                          fx=self.intr.get("fx", 615.0))
                depth_ok = np.any(np.isfinite(depth_map))

            # ── 检测 ──
            det = self.detector.best(left_bgr, prompt=self.detector.prompt_dog) \
                  if hasattr(self.detector, "prompt_dog") else self.detector.best(left_bgr)

            target_out: Optional[Dict[str, Any]] = None
            detect_ok = det is not None and det.get("score", 0) > 0.3

            if detect_ok and depth_ok and depth_map is not None:
                box = det["box"]
                d_center = box_center_depth(depth_map, box)
                if d_center is not None and 0.1 < d_center < 15.0:
                    u = (box[0] + box[2]) / 2.0
                    v = (box[1] + box[3]) / 2.0
                    X_c, Y_c, Z_c = camera_pixel_to_3d(u, v, d_center, self.intr)
                    X_w, Y_w, Z_w = apply_transform(X_c, Y_c, Z_c, self.R_vc, self.t_vc)
                    target_out = {
                        "name": "Unitree GO2",
                        "label": det["label"],
                        "x_m": round(X_w, 4),
                        "y_m": round(Y_w, 4),
                        "z_m": round(Z_w, 4),
                        "confidence": round(det["score"], 3),
                        "depth_m": round(d_center, 3),
                        "box_xyxy": box,
                        "ts_ms": int(time.time() * 1000),
                    }

            # ── 可选：也追无人机 ──
            drone_out = None
            if hasattr(self.detector, "prompt_drone"):
                det2 = self.detector.best(left_bgr, prompt=self.detector.prompt_drone)
                if det2 and det2.get("score", 0) > 0.3 and depth_ok and depth_map is not None:
                    d2 = box_center_depth(depth_map, det2["box"])
                    if d2 is not None:
                        u2 = (det2["box"][0] + det2["box"][2]) / 2.0
                        v2 = (det2["box"][1] + det2["box"][3]) / 2.0
                        X_c, Y_c, Z_c = camera_pixel_to_3d(u2, v2, d2, self.intr)
                        X_w, Y_w, Z_w = apply_transform(X_c, Y_c, Z_c, self.R_vc, self.t_vc)
                        drone_out = {
                            "name": "AeroCopilot (vision)",
                            "x_m": round(X_w, 4), "y_m": round(Y_w, 4), "z_m": round(Z_w, 4),
                            "confidence": round(det2["score"], 3), "depth_m": round(d2, 3),
                        }

            # ── 更新公共状态 ──
            frame_dt_ms = (time.monotonic() - t0) * 1000
            with self._lock:
                self.connected = True
                self.latest["target"] = target_out
                self.latest["drone"] = drone_out
                self.latest["info"] = {
                    "depth_ok": depth_ok,
                    "detect_ok": detect_ok,
                    "last_dt_ms": round(frame_dt_ms, 1),
                    "camera": self.cam.__class__.__name__,
                    "detector": self.detector.__class__.__name__,
                }

            # 节流 ~15Hz
            remain = 0.066 - (time.monotonic() - t0)
            if remain > 0: time.sleep(remain)
