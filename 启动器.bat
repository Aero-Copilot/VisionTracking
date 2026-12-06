@echo off
REM 用系统 Python（有 tkinter）启动启动选择器
REM 主程序 vicon_control_web.py 仍用 python310（里面已硬编码）
cd /d "%~dp0"
python launcher_gui.py
