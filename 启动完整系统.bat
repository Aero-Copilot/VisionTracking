@echo off
chcp 65001 >nul
set VICON_HOST=192.168.10.1
set ONBOARD_HOST=127.0.0.1
set VISION_CAMERA=mock
echo ============================================
echo   🖥️ Vicon AeroCopilot · 真 Vicon + MockRDK
echo   浏览器访问: http://localhost:8765/
echo   Ctrl+C 退出
echo ============================================
start "MockRDK 机载" cmd /c "%~dp0python310\python.exe -c "import sys; sys.path.insert(0, r'%~dp0'); from ground_station.vicon.mock_rdk import MockRDK; r=MockRDK(); r.start(); import time; while True: time.sleep(1)""
timeout /t 2 /nobreak >nul
"%~dp0python310\python.exe" "%~dp0vicon_control_web.py"
pause
