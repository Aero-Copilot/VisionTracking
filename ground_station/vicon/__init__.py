"""Vicon 定位子系统 — AeroCopilot 6DoF 闭环跟随

子模块:
  source      Vicon 100Hz 拉帧
  autopilot   P 控制自动跟随（边转边飞）
  link        高频 TCP 客户端（不等 ack）
  mock_vicon  SDK 替身（闭环仿真用）
  mock_rdk    假机载（带动力学）
  arena       运动区域管理器（相机包围盒 + 收缩 + 高度）
"""
from .source import ViconSource
from .autopilot import Autopilot
from .link import OnboardLink
from .mock_vicon import install_mock_vicon, FakeViconDataStream
from .mock_rdk import MockRDK
from .arena import ArenaManager

__all__ = [
    "ViconSource", "Autopilot", "OnboardLink",
    "install_mock_vicon", "FakeViconDataStream", "MockRDK",
    "ArenaManager",
]
