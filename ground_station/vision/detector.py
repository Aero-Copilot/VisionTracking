"""
detector.py — 云端大模型开放词汇目标检测

设计：
  用户（或机载端）部署一个视觉推理服务，HTTP JSON 接口：
    POST /detect  {"image": "<base64 jpeg>", "prompt": "dog"}
    → {"boxes": [[x1,y1,x2,y2], ...], "scores": [0.92, ...], "labels": ["dog", ...]}

  支持任意后端：Grounding DINO Online Demo / YOLO-World / Florence / GPT-4V 都行。
  我们只关心 HTTP 协议 + base64 JPEG 输入。

  默认给一个"Mock 检测器"（画个固定框在图中央），无网络也能跑。
"""
from __future__ import annotations

import base64
import io
import json
import os
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


def _try_import_cv2():
    try:
        import cv2; return cv2
    except ImportError: return None


def _image_to_base64_jpg(img_bgr: np.ndarray, quality: int = 85) -> str:
    cv2 = _try_import_cv2()
    enc, buf = cv2.imencode(".jpg", img_bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return base64.b64encode(buf.tobytes()).decode("ascii")


class CloudDetector:
    """云端大模型开放词汇检测。"""

    def __init__(self, url: str, api_key: str = "",
                 timeout_s: float = 5.0) -> None:
        self.url = url.rstrip("/")
        self.api_key = api_key
        self.timeout_s = timeout_s
        self.prompt_dog = os.environ.get("VISION_DOG_PROMPT", "dog, robot dog, quadruped, unitree go2")
        self.prompt_drone = os.environ.get("VISION_DRONE_PROMPT", "drone, quadcopter, uav")

    def detect(self, img_bgr: np.ndarray, prompt: Optional[str] = None) -> List[Dict[str, Any]]:
        """检测，返回 [{"box":[x1,y1,x2,y2], "score":0.92, "label":"dog"}, ...]"""
        import requests
        base64 = _image_to_base64_jpg(img_bgr)
        body = {"image": base64, "prompt": prompt or self.prompt_dog}
        headers = {"Content-Type": "application/json"}
        if self.api_key:
            headers["Authorization"] = f"Bearer {self.api_key}"
        t0 = time.monotonic()
        try:
            r = requests.post(self.url, json=body, headers=headers, timeout=self.timeout_s)
            r.raise_for_status()
            data = r.json()
        except Exception as e:
            print(f"  [CloudDetector] FAIL: {e}")
            return []
        dt_ms = (time.monotonic() - t0) * 1000
        # 兼容多种后端输出格式
        boxes = data.get("boxes", data.get("predictions", []))
        scores = data.get("scores", [1.0] * len(boxes))
        labels = data.get("labels", [prompt] * len(boxes))
        out: List[Dict[str, Any]] = []
        for b, s, l in zip(boxes, scores, labels):
            b = [int(v) for v in b[:4]]
            out.append({"box": b, "score": float(s), "label": str(l), "dt_ms": round(dt_ms, 1)})
        return out

    def best(self, img_bgr: np.ndarray, prompt: Optional[str] = None) -> Optional[Dict[str, Any]]:
        """取 score 最高的那个。"""
        results = self.detect(img_bgr, prompt)
        if not results: return None
        return max(results, key=lambda x: x["score"])


class MockDetector:
    """Mock — 无网络时也能跑，固定在图中央画框（模拟 GO2 位置随时间移动）。"""

    def __init__(self) -> None:
        self._t0 = time.monotonic()

    def detect(self, img_bgr: np.ndarray, prompt: Optional[str] = None) -> List[Dict[str, Any]]:
        h, w = img_bgr.shape[:2]
        t = time.monotonic() - self._t0
        cx = w/2 + 80 * np.sin(t * 0.6)
        cy = h/2 + 40 * np.cos(t * 0.4)
        bw, bh = 120, 100
        x1, y1 = int(cx - bw/2), int(cy - bh/2)
        x2, y2 = int(cx + bw/2), int(cy + bh/2)
        return [{"box": [x1, y1, x2, y2], "score": 0.92, "label": "robot dog", "dt_ms": 0.0}]

    def best(self, img_bgr: np.ndarray, prompt: Optional[str] = None) -> Optional[Dict[str, Any]]:
        r = self.detect(img_bgr, prompt)
        return r[0] if r else None


def make_detector() -> Any:
    """根据环境变量自动选择检测器。"""
    url = os.environ.get("VISION_DETECT_URL", "")
    key = os.environ.get("VISION_DETECT_KEY", "")
    if url:
        print(f"  [Vision] CloudDetector → {url}")
        return CloudDetector(url=url, api_key=key)
    print("  [Vision] MockDetector (VISION_DETECT_URL 未设置)")
    return MockDetector()
