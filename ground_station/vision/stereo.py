"""
stereo.py — 双目相机接口 + 深度计算

硬件选型：
  - RealSense D435/D455 (待订) — pyrealsense2 SDK，最省心
  - 双 USB 相机 — cv2.VideoCapture(0/1) 分别开
  - 工业相机 (Basler/海康) — Pylon/MVS SDK

深度算法：OpenCV StereoSGBM (CPU, S100 上 ~30ms/frame, 够用)
           或 StereoSGBM_create + WLS filter 精修

手眼标定参数 (相机内参 + 畸变 + 外参) 存在 vision/calib.json。
"""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Any, Dict, Optional, Tuple

import numpy as np


def _try_import_cv2():
    try:
        import cv2
        return cv2
    except ImportError:
        return None


def _try_import_rs():
    try:
        import pyrealsense2 as rs
        return rs
    except ImportError:
        return None


# ── 默认 RealSense D435 内参 (出厂近似值，实际从相机读取) ──
# 等拿到相机再跑 calibrate_intrinsics() 覆盖
DEFAULT_INTRINSICS = {
    "width": 640,
    "height": 480,
    "fx": 615.0, "fy": 615.0,
    "cx": 319.5, "cy": 239.5,
    "k1": -0.10, "k2": 0.05, "k3": 0.0,
    "p1": 0.0, "p2": 0.0,
    "baseline_m": 0.05,   # D435 基线 ~5cm
}


class StereoCamera:
    """双目相机 — 抽象基类，支持 RealSense / 双 USB / Mock。"""

    def __init__(self, calib_path: Optional[str] = None) -> None:
        self._calib_path = calib_path
        self.intr = self._load_calib()
        self._open: bool = False

    def _load_calib(self) -> Dict[str, Any]:
        p = self._calib_path or os.path.join(os.path.dirname(__file__), "calib.json")
        if os.path.isfile(p):
            with open(p, "r", encoding="utf-8") as f:
                return json.load(f)
        return DEFAULT_INTRINSICS

    # ── 子类实现 ──
    def open(self) -> None: raise NotImplementedError
    def close(self) -> None: raise NotImplementedError
    def grab(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """返回 (left_bgr, right_bgr) 或 None。"""
        raise NotImplementedError


class RealSenseStereo(StereoCamera):
    """RealSense D435/D455 — pyrealsense2。"""

    def __init__(self, width: int = 640, height: int = 480, fps: int = 30) -> None:
        super().__init__()
        self._w, self._h, self._fps = width, height, fps
        self._pipeline = None
        self._align = None

    def open(self) -> None:
        rs = _try_import_rs()
        if rs is None:
            raise RuntimeError("pyrealsense2 未安装。pip install pyrealsense2")
        pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, self._w, self._h, rs.format.bgr8, self._fps)
        cfg.enable_stream(rs.stream.depth, self._w, self._h, rs.format.z16, self._fps)
        pipeline.start(cfg)
        self._pipeline = pipeline
        self._open = True

    def close(self) -> None:
        if self._pipeline:
            try: self._pipeline.stop()
            except Exception: pass
        self._open = False

    def grab(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        if not self._open:
            return None
        frames = self._pipeline.wait_for_frames(1000)
        color = np.asanyarray(frames.get_color_frame().get_data())
        depth_raw = np.asanyarray(frames.get_depth_frame().get_data())
        # depth_raw 直接就是 depth in mm → 后面 detector 用
        return color, depth_raw


class DualUSBStereo(StereoCamera):
    """两个 USB 相机分别当左右目 (待订)。"""

    def __init__(self, left_idx: int = 0, right_idx: int = 1) -> None:
        super().__init__()
        self._li, self._ri = left_idx, right_idx
        self._lcap = self._rcap = None

    def open(self) -> None:
        cv2 = _try_import_cv2()
        if cv2 is None:
            raise RuntimeError("cv2 未安装")
        self._lcap = cv2.VideoCapture(self._li)
        self._rcap = cv2.VideoCapture(self._ri)
        self._open = self._lcap.isOpened() and self._rcap.isOpened()

    def close(self) -> None:
        for c in (self._lcap, self._rcap):
            if c: c.release()
        self._open = False

    def grab(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        if not self._open: return None
        cv2 = _try_import_cv2()
        ok_l, left = self._lcap.read()
        ok_r, right = self._rcap.read()
        if not (ok_l and ok_r): return None
        return left, right


class MockStereo(StereoCamera):
    """Mock — 无相机时也能跑，输出固定合成图。"""

    def __init__(self) -> None:
        super().__init__()
        self._open = True
        self._frame_count = 0

    def open(self) -> None: self._open = True
    def close(self) -> None: self._open = False

    def grab(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        cv2 = _try_import_cv2()
        if cv2 is None: return None
        self._frame_count += 1
        # 合成一个有轻微视差的两图（GO2 在图中移动）
        h, w = self.intr["height"], self.intr["width"]
        t = self._frame_count * 0.05
        center = (int(w/2 + 80*np.sin(t)), int(h/2 + 40*np.cos(t)))
        left = np.zeros((h, w, 3), dtype=np.uint8)
        right = np.zeros((h, w, 3), dtype=np.uint8)
        cv2.circle(left, center, 50, (255, 180, 60), -1)
        cv2.circle(right, (center[0] - 10, center[1]), 50, (255, 180, 60), -1)
        return left, right


# ═══════════════════════════════════════════════════════════
# 深度计算 (OpenCV StereoSGBM)
# ═══════════════════════════════════════════════════════════

def compute_depth(left_bgr: np.ndarray, right_bgr: np.ndarray,
                  baseline_m: float = 0.05, fx: float = 615.0) -> np.ndarray:
    """StereoSGBM 算深度图 (float32, 单位 m)。"""
    cv2 = _try_import_cv2()
    if cv2 is None: return np.full(left_bgr.shape[:2], np.nan, dtype=np.float32)
    gray_l = cv2.cvtColor(left_bgr, cv2.COLOR_BGR2GRAY) if left_bgr.ndim == 3 else left_bgr
    gray_r = cv2.cvtColor(right_bgr, cv2.COLOR_BGR2GRAY) if right_bgr.ndim == 3 else right_bgr
    gray_l = cv2.resize(gray_l, (640, 480))
    gray_r = cv2.resize(gray_r, (640, 480))

    stereo = cv2.StereoSGBM_create(
        numDisparities=96, blockSize=9, P1=8*9*9, P2=32*9*9,
        disp12MaxDiff=1, uniquenessRatio=10, speckleWindowSize=100, speckleRange=2,
    )
    disp = stereo.compute(gray_l, gray_r).astype(np.float32) / 16.0
    # 视差 → 深度: Z = fx * baseline / disparity
    depth = np.where(disp > 1.0, fx * baseline_m / np.maximum(disp, 0.1), np.nan)
    return depth   # float32, shape (H, W), unit m


def box_center_depth(depth_map: np.ndarray, box_xyxy: Tuple[int, int, int, int],
                     kernel: int = 7) -> Optional[float]:
    """在 bbox 中心区域取平均深度，过滤离群点。"""
    x1, y1, x2, y2 = map(int, box_xyxy)
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    h, w = depth_map.shape
    half = kernel // 2
    x1k, x2k = max(0, cx - half), min(w, cx + half + 1)
    y1k, y2k = max(0, cy - half), min(h, cy + half + 1)
    patch = depth_map[y1k:y2k, x1k:x2k]
    valid = patch[np.isfinite(patch) & (patch > 0.1) & (patch < 15.0)]
    if valid.size == 0: return None
    return float(np.median(valid))  # 中值抗噪声
