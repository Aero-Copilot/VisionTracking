"""
ground_station/vision/ — 大模型视觉追踪 GO2
============================================

核心链路：

  双目相机 → 左右灰度图
        ↓
  OpenCV StereoSGBM → 深度图 (CPU 跑, ~30ms/frame)
        ↓
  云端大模型 API → GO2 的 2D bounding box
        ↓
  box 中心 (u,v) + 深度图 → 相机坐标系 3D (X_c, Y_c, Z_c)
        ↓
  手眼标定矩阵 T_vc → Vicon 世界坐标系 3D (X_v, Y_v, Z_v)
        ↓
  VisionSource.latest["target"] = {...}  (和 ViconSource 同接口)

模块：
  stereo      双目相机接口 + 深度计算
  detector    云端大模型 API 封装
  calibrate   手眼标定
  source      拉帧线程，输出 GO2 / drone 6DoF
"""
