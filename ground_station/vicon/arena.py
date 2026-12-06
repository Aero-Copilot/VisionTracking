"""
arena.py — 运动区域管理器

从 arena.json 加载包围盒，支持运行时调节 shrink_half_m / height_m，
并提供 clamp() 把坐标强制拉回合法区域。

用法::

    arena = ArenaManager()  # 默认加载同目录 arena.json
    arena.set_shrink(0.3)   # 或调节
    arena.set_height(2.5)
    arena.clamp_position(x, y, z) → (x, y, z, clamped_flag)
"""
from __future__ import annotations

import json
import math
import os
import threading
from typing import Dict, Tuple


class ArenaManager:
    """运动区域 —— 由 8 台相机 X/Y 包围盒 + 收缩量 + 高度 构成的长方体。"""

    def __init__(self, json_path: str | None = None) -> None:
        if json_path is None:
            json_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "arena.json")
        self._json_path = json_path
        self._lock = threading.Lock()
        self._cfg = self._load()
        self._recompute()

    # ── 加载 / 保存 ──

    def _load(self) -> Dict:
        with open(self._json_path, "r", encoding="utf-8") as f:
            return json.load(f)

    def save(self) -> None:
        with open(self._json_path, "w", encoding="utf-8") as f:
            json.dump(self._cfg, f, indent=2, ensure_ascii=False)

    # ── 参数调节 ──

    def set_shrink(self, shrink_half_m: float) -> Dict:
        """单侧收缩量（默认 0.5m → 两侧共 1m）。"""
        shrink_half_m = max(0.0, min(2.0, float(shrink_half_m)))
        with self._lock:
            self._cfg["shrink_half_m"] = shrink_half_m
            self._recompute()
            return self.snapshot()

    def set_height(self, height_m: float) -> Dict:
        """运动区域高度（默认 2.0m）。"""
        height_m = max(0.5, min(10.0, float(height_m)))
        with self._lock:
            self._cfg["height_m"] = height_m
            self._recompute()
            return self.snapshot()

    def set_target_z(self, z: float) -> float:
        """把期望高度 clamp 到 arena 的 Z 范围。"""
        with self._lock:
            z_min, z_max = self._cfg["z_min"], self._cfg["z_max"]
        return max(z_min + 0.1, min(z_max - 0.1, z))

    def _recompute(self) -> None:
        cam = self._cfg["camera_box"]
        s = self._cfg["shrink_half_m"]
        h = self._cfg["height_m"]
        self._cfg["x_min"] = round(cam["x_min"] + s, 4)
        self._cfg["x_max"] = round(cam["x_max"] - s, 4)
        self._cfg["y_min"] = round(cam["y_min"] + s, 4)
        self._cfg["y_max"] = round(cam["y_max"] - s, 4)
        self._cfg["z_min"] = 0.0
        self._cfg["z_max"] = h
        self._cfg["width_x"] = round(self._cfg["x_max"] - self._cfg["x_min"], 4)
        self._cfg["width_y"] = round(self._cfg["y_max"] - self._cfg["y_min"], 4)
        self._cfg["center_x"] = round((self._cfg["x_min"] + self._cfg["x_max"]) / 2, 4)
        self._cfg["center_y"] = round((self._cfg["y_min"] + self._cfg["y_max"]) / 2, 4)

    def snapshot(self) -> Dict:
        with self._lock:
            return dict(self._cfg)

    # ── Clamp（对外接口） ──

    def clamp_position(self, x: float, y: float, z: float) -> Tuple[float, float, float, bool]:
        """把 (x,y,z) clamp 到 arena 内，返回 (new_x, new_y, new_z, 是否被修改)。"""
        with self._lock:
            x_min, x_max = self._cfg["x_min"], self._cfg["x_max"]
            y_min, y_max = self._cfg["y_min"], self._cfg["y_max"]
            z_min, z_max = self._cfg["z_min"], self._cfg["z_max"]
        ox, oy, oz = x, y, z
        x = max(x_min, min(x_max, x))
        y = max(y_min, min(y_max, y))
        z = max(z_min, min(z_max, z))
        return round(x, 4), round(y, 4), round(z, 4), (x != ox or y != oy or z != oz)

    def clamp_distance(self, x: float, y: float, dist: float, yaw_deg: float) -> float:
        """把"沿当前 yaw 前飞 dist"的终点 clamp 到 arena 内，返回可行最大距离。"""
        import math
        rad = math.radians(yaw_deg)
        cos_a, sin_a = math.cos(rad), math.sin(rad)
        # 从 (x,y) 朝 (cos_a, sin_a) 方向延伸，求能走的最大 t
        max_t = dist
        with self._lock:
            x_min, x_max = self._cfg["x_min"], self._cfg["x_max"]
            y_min, y_max = self._cfg["y_min"], self._cfg["y_max"]
        for bound, axis, sign in [(x_max, "x", 1), (x_min, "x", -1),
                                   (y_max, "y", 1), (y_min, "y", -1)]:
            if axis == "x":
                denom = cos_a * sign
                if abs(denom) > 1e-9:
                    t = (bound - x) / denom
                else:
                    continue
            else:
                denom = sin_a * sign
                if abs(denom) > 1e-9:
                    t = (bound - y) / denom
                else:
                    continue
            if t > 0 and t < max_t:
                # 再检查这个 t 下另一轴也不越界
                nx = x + cos_a * t
                ny = y + sin_a * t
                if x_min - 1e-6 <= nx <= x_max + 1e-6 and y_min - 1e-6 <= ny <= y_max + 1e-6:
                    max_t = t
        return round(max_t, 4)
