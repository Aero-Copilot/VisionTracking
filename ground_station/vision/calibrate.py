"""
calibrate.py — 手眼标定 (Eye-in-Hand)

目标：把相机坐标系的 3D 点变换到 Vicon 世界坐标系。
  T_vc = 手眼标定矩阵 (4x4, 相机 → Vicon 世界)

两种标定方式：
  1) 简易：在 Vicon 场地里摆几个已知 (Vicon_X, Vicon_Y, Vicon_Z) 的点，
     相机拍下来测出 (u, v) + 深度 Zc → 相机 3D → 最小二乘求 T_vc
  2) 完整：OpenCV solvePnP + Vicon 测量一组标定板的 pose

简易版先做（够用，等相机到货后换成完整标定）。
"""
from __future__ import annotations

import json
import os
from typing import Dict, List, Optional

import numpy as np


def load_calib(path: str) -> Dict:
    """读手眼标定矩阵。"""
    if not os.path.isfile(path):
        return {"R_vc": np.eye(3).tolist(), "t_vc": [0, 0, 0], "camera_intr": {}}
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def apply_transform(x_c: float, y_c: float, z_c: float,
                    R_vc: np.ndarray, t_vc: np.ndarray) -> Tuple[float, float, float]:
    """相机坐标系 3D → Vicon 世界坐标系 3D。"""
    p = np.array([x_c, y_c, z_c])
    v = R_vc @ p + t_vc
    return float(v[0]), float(v[1]), float(v[2])


def camera_pixel_to_3d(u: float, v: float, depth_m: float,
                       intr: Dict) -> Tuple[float, float, float]:
    """像素坐标 + 深度 → 相机坐标系 (OpenCV: X 右, Y 下, Z 前)。"""
    fx = intr.get("fx", 615.0)
    fy = intr.get("fy", 615.0)
    cx = intr.get("cx", 319.5)
    cy = intr.get("cy", 239.5)
    X_c = (u - cx) * depth_m / fx
    Y_c = (v - cy) * depth_m / fy
    Z_c = depth_m
    return X_c, Y_c, Z_c


def fit_transform(world_pts: List[List[float]], camera_pts: List[List[float]]) -> Tuple[np.ndarray, np.ndarray]:
    """最小二乘求 R, t 使 R @ c_i + t ≈ w_i (ICP-like)。"""
    W = np.array(world_pts)    # Nx3, Vicon 世界坐标
    C = np.array(camera_pts)   # Nx3, 相机坐标

    wc, cc = W.mean(axis=0), C.mean(axis=0)
    Wc, Cc = W - wc, C - cc
    H = Cc.T @ Wc
    U, S, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    t = wc - R @ cc
    return R, t
