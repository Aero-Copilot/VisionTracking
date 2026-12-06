"""
launcher_gui.py — 启动选择界面（tkinter）

根据实际硬件连接状态，自动推荐最优组合。一键启动 vicon_control_web.py。
"""
from __future__ import annotations

import os, socket, subprocess, sys, threading, time, tkinter as tk
from tkinter import ttk, messagebox

_HERE = os.path.dirname(os.path.abspath(__file__))
# python310 不在仓库里，在 E:\vicon_bridge\python310（或找临近的）
_candidates = [
    os.path.join(_HERE, "python310", "python.exe"),
    os.path.join(os.path.dirname(_HERE), "vicon_bridge", "python310", "python.exe"),
    r"E:\vicon_bridge\python310\python.exe",
]
PY = next((p for p in _candidates if os.path.isfile(p)), _candidates[0])
MAIN = os.path.join(_HERE, "vicon_control_web.py")


def _ok(): return "#4ade80"
def _warn(): return "#fbbf24"
def _fail(): return "#f87171"
def _dim(): return "#6b7280"
def _fg(): return "#e5e7eb"
def _bg(): return "#1f2937"
def _bg2(): return "#111827"
def _accent(): return "#35d0e8"


def tcp_ok(ip: str, port: int, timeout: float = 0.8) -> bool:
    s = socket.socket()
    s.settimeout(timeout)
    try:
        s.connect((ip, port)); s.close(); return True
    except Exception:
        return False


def python_pkg(pkg: str) -> bool:
    try:
        r = subprocess.run([PY, "-c", f"import importlib.util; exit(0 if importlib.util.find_spec('{pkg}') else 1)"],
                          capture_output=True, timeout=10, cwd=_HERE)
        return r.returncode == 0
    except Exception:
        return False


def scan_hardware(result: dict) -> None:
    def put(k, v, t): result[k] = {"ok": v, "text": t}
    put("vicon", tcp_ok("192.168.10.1", 801), "192.168.10.1:801")
    put("onboard", tcp_ok("10.42.0.1", 9527), "10.42.0.1:9527")
    put("realsense", python_pkg("pyrealsense2"), "pyrealsense2 SDK")
    put("opencv", python_pkg("cv2"), "OpenCV")
    try:
        r = subprocess.run(["powershell", "-NoProfile", "-Command",
            "Get-PnpDevice -Class Camera -ErrorAction SilentlyContinue | Select-Object -ExpandProperty FriendlyName"],
            capture_output=True, text=True, timeout=8)
        cams = [l.strip() for l in r.stdout.strip().splitlines() if l.strip()]
        put("usb_camera", len(cams) > 0, f"{len(cams)} 台 USB: {', '.join(cams[:2])}" if cams else "未检测到")
    except Exception:
        put("usb_camera", False, "未检测到")


class LauncherApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title("Vicon AeroCopilot 启动器")
        root.geometry("740x760")
        root.configure(bg=_bg())
        root.resizable(False, False)

        self.hw: dict = {}
        self.proc: subprocess.Popen | None = None
        self._running = False

        self._build()
        self._start_scan()
        self._poll()

    def _build(self) -> None:
        # 标题
        hdr = tk.Frame(self.root, bg=_bg2()); hdr.pack(fill="x")
        tk.Label(hdr, text="🖥️  Vicon AeroCopilot 启动选择器",
                 bg=_bg2(), fg=_fg(), font=("Microsoft YaHei UI", 16, "bold")).pack(side="left", padx=16, pady=10)
        tk.Label(hdr, text="实时扫描硬件 · 推荐最优组合",
                 bg=_bg2(), fg=_dim(), font=("Microsoft YaHei UI", 9)).pack(side="left", padx=4)

        # ── 硬件状态面板 ──
        hwp = tk.LabelFrame(self.root, text=" 硬件连接状态  ", bg=_bg(), fg=_accent(),
                            font=("Microsoft YaHei UI", 10, "bold"))
        hwp.pack(fill="x", padx=16, pady=(8, 4))

        self.status_labels: dict = {}
        rows = [
            ("Vicon 动捕", "vicon", "192.168.10.1:801"),
            ("机载 RDK",   "onboard", "10.42.0.1:9527"),
            ("RealSense",  "realsense", "pyrealsense2 SDK"),
            ("OpenCV",     "opencv", "视觉后端"),
            ("USB 相机",   "usb_camera", "双目 / 单目"),
        ]
        for i, (name, key, hint) in enumerate(rows):
            row = tk.Frame(hwp, bg=_bg()); row.pack(fill="x", padx=12, pady=3)
            tk.Label(row, text="●", bg=_bg(), fg=_dim(), font=("", 11)).pack(side="left")
            tk.Label(row, text=f" {name}", bg=_bg(), fg=_fg(), width=12, anchor="w",
                     font=("Microsoft YaHei UI", 10)).pack(side="left")
            lbl = tk.Label(row, text="扫描中...", bg=_bg(), fg=_dim(), anchor="w",
                           font=("Microsoft YaHei UI", 10))
            lbl.pack(side="left", fill="x", expand=True)
            self.status_labels[key] = lbl

        # ── 推荐面板 ──
        recp = tk.LabelFrame(self.root, text=" 推荐启动方案  ", bg=_bg(), fg=_accent(),
                             font=("Microsoft YaHei UI", 10, "bold"))
        recp.pack(fill="x", padx=16, pady=4)
        self.rec_desc = tk.Label(recp, text="正在扫描硬件...", bg=_bg(), fg=_dim(),
                                  justify="left", anchor="w", wraplength=680,
                                  font=("Microsoft YaHei UI", 10))
        self.rec_desc.pack(fill="x", padx=12, pady=6)

        # ── 手动配置 ──
        cfg = tk.LabelFrame(self.root, text=" 手动覆盖（自动会根据硬件填推荐值）  ", bg=_bg(), fg=_accent(),
                            font=("Microsoft YaHei UI", 10, "bold"))
        cfg.pack(fill="x", padx=16, pady=4)

        def addrow(parent, label, var, choices):
            r = tk.Frame(parent, bg=_bg()); r.pack(fill="x", padx=12, pady=3)
            tk.Label(r, text=label, bg=_bg(), fg=_fg(), width=12, anchor="w",
                     font=("Microsoft YaHei UI", 10)).pack(side="left")
            cb = ttk.Combobox(r, textvariable=var, values=choices, state="readonly", width=30,
                              font=("Microsoft YaHei UI", 10))
            cb.pack(side="left"); return cb

        self.vicon_mode = tk.StringVar(value="自动")
        self.onboard_mode = tk.StringVar(value="自动")
        self.vision_mode = tk.StringVar(value="自动")
        self.detect_mode = tk.StringVar(value="自动")
        self.track_source = tk.StringVar(value="自动 (Vicon优先)")

        addrow(cfg, "Vicon",     self.vicon_mode,   ["自动", "真实 192.168.10.1", "Mock"])
        addrow(cfg, "机载",      self.onboard_mode,  ["自动", "真实 10.42.0.1", "MockRDK"])
        addrow(cfg, "双目相机", self.vision_mode,   ["自动", "Mock", "RealSense", "DualUSB", "关闭"])
        addrow(cfg, "检测器",   self.detect_mode,   ["自动", "Mock", "云端 API (VISION_DETECT_URL)"])
        addrow(cfg, "追踪源",   self.track_source,  ["自动 (Vicon优先)", "Vicon", "Vision", "混合 promote"])

        # ── 按钮 ──
        btns = tk.Frame(self.root, bg=_bg()); btns.pack(fill="x", padx=16, pady=(12, 6))
        self.start_btn = tk.Button(btns, text="▶ 启动", bg=_accent(), fg="black",
                                    font=("Microsoft YaHei UI", 12, "bold"),
                                    padx=24, pady=8, cursor="hand2",
                                    command=self._on_start)
        self.start_btn.pack(side="left")
        self.stop_btn = tk.Button(btns, text="■ 停止", bg=_fail(), fg="white",
                                   font=("Microsoft YaHei UI", 11),
                                   padx=16, pady=8, cursor="hand2", state="disabled",
                                   command=self._on_stop)
        self.stop_btn.pack(side="left", padx=8)
        self.open_btn = tk.Button(btns, text="🌐 打开 Web →", bg=_bg2(), fg=_fg(),
                                   font=("Microsoft YaHei UI", 10),
                                   padx=12, pady=8, cursor="hand2", state="disabled",
                                   command=self._open_web)
        self.open_btn.pack(side="left", padx=8)

        # ── 后端输出 ──
        logbox = tk.LabelFrame(self.root, text=" 后端日志  ", bg=_bg(), fg=_accent(),
                                font=("Microsoft YaHei UI", 10, "bold"))
        logbox.pack(fill="both", expand=True, padx=16, pady=(4, 12))
        self.log = tk.Text(logbox, bg="#0b1120", fg="#cbd5e1", height=10, state="disabled",
                           font=("Consolas", 9), wrap="word")
        self.log.pack(fill="both", expand=True, padx=6, pady=6)

    # ── 扫描 + 推荐 ──

    def _start_scan(self) -> None:
        threading.Thread(target=scan_hardware, args=(self.hw,), daemon=True).start()

    def _poll(self) -> None:
        for key, lbl in self.status_labels.items():
            if key in self.hw:
                v = self.hw[key]
                is_optional = key in ("realsense", "usb_camera")
                color = _ok() if v["ok"] else (_warn() if is_optional else _fail())
                icon = "✓" if v["ok"] else ("△" if is_optional else "✗")
                lbl.configure(text=f" {icon}  {v['text']}", fg=color)
        if self.hw:
            self._update_rec()
        self.root.after(300, self._poll)

    def _update_rec(self) -> None:
        h = self.hw
        v_ok = h.get("vicon", {}).get("ok", False)
        r_ok = h.get("onboard", {}).get("ok", False)
        rs_ok = h.get("realsense", {}).get("ok", False)
        usb_ok = h.get("usb_camera", {}).get("ok", False)

        parts = []
        parts.append(("✅" if v_ok else "🎭") + " Vicon: " +
                     ("真实 192.168.10.1" if v_ok else "Mock（等连 Vicon）"))
        parts.append(("✅" if r_ok else "🎭") + " 机载: " +
                     ("真实 10.42.0.1" if r_ok else "MockRDK 127.0.0.1（机载没开）"))
        parts.append(("✅" if rs_ok else ("⚠️" if usb_ok else "🎭")) + " 双目: " +
                     ("RealSense" if rs_ok else ("DualUSB（待双目标定）" if usb_ok else "Mock 合成图（相机未到货）")))
        parts.append("🎭 检测器: Mock（VISION_DETECT_URL 未设置）")
        parts.append(("🎯 追踪源: Vicon target（精度高）" if v_ok else
                      "🎯 追踪源: Vision promote（无 Vicon 时视觉替代）"))
        parts.append("")
        parts.append("  → 也可以在「手动覆盖」下拉框里改，GUI 会帮你填推荐值")
        self.rec_desc.configure(text="\n".join(parts))

        if self.vicon_mode.get() == "自动":
            self.vicon_mode.set("真实 192.168.10.1" if v_ok else "Mock")
        if self.onboard_mode.get() == "自动":
            self.onboard_mode.set("真实 10.42.0.1" if r_ok else "MockRDK")
        if self.vision_mode.get() == "自动":
            self.vision_mode.set("RealSense" if rs_ok else ("DualUSB" if usb_ok else "Mock"))

    # ── 启动 / 停止 ──

    def _on_start(self) -> None:
        if self._running: return
        env = os.environ.copy()
        # 确保 python310 目录在 PATH（dll 搜索）
        py_dir = os.path.dirname(PY)
        env["PATH"] = py_dir + os.pathsep + env.get("PATH", "")

        cmd = [PY, MAIN]
        mock_needed = False
        if self.onboard_mode.get() == "MockRDK":
            mock_needed = True
        if self.vicon_mode.get() == "Mock":
            mock_needed = True

        if mock_needed:
            cmd.append("--mock")
            if self.vicon_mode.get() == "真实 192.168.10.1":
                env["VICON_HOST"] = "192.168.10.1"
            env["ONBOARD_HOST"] = "127.0.0.1"
        else:
            env["VICON_HOST"] = "192.168.10.1"
            env["ONBOARD_HOST"] = "10.42.0.1"

        vmode = self.vision_mode.get()
        if vmode == "关闭":
            env["VISION_CAMERA"] = "mock"
        elif vmode != "自动":
            m = {"Mock": "mock", "RealSense": "realsense", "DualUSB": "dualusb"}.get(vmode, "mock")
            env["VISION_CAMERA"] = m

        dmode = self.detect_mode.get()
        if dmode != "自动" and "云端" in dmode and not os.environ.get("VISION_DETECT_URL"):
            self._log("⚠️  选了云端 API 但 VISION_DETECT_URL 没设，会 fallback 到 Mock")

        tmode = self.track_source.get()
        if tmode == "Vision":
            env["TRACK_SOURCE"] = "vision"

        creation = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
        try:
            self.proc = subprocess.Popen(
                cmd, cwd=_HERE, env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                creationflags=creation)
        except Exception as e:
            messagebox.showerror("启动失败", str(e))
            return

        self._running = True
        self.start_btn.configure(state="disabled", text="● 运行中...")
        self.stop_btn.configure(state="normal")
        self.open_btn.configure(state="normal")
        self._log(f"\n▶ 启动: {' '.join(cmd)}")
        threading.Thread(target=self._read_log, daemon=True).start()

    def _on_stop(self) -> None:
        if self.proc:
            try: self.proc.kill()
            except Exception: pass
        self.proc = None
        self._running = False
        self.start_btn.configure(state="normal", text="▶ 启动")
        self.stop_btn.configure(state="disabled")
        self.open_btn.configure(state="disabled")
        self._log("\n■ 已停止")

    def _open_web(self) -> None:
        import webbrowser
        webbrowser.open("http://localhost:8765/")

    def _read_log(self) -> None:
        assert self.proc and self.proc.stdout
        for line in self.proc.stdout:
            txt = line.decode("utf-8", errors="replace").rstrip()
            if txt: self._log(txt)

    def _log(self, msg: str) -> None:
        def _do():
            self.log.configure(state="normal")
            self.log.insert("end", msg + "\n")
            self.log.see("end")
            self.log.configure(state="disabled")
        self.root.after(0, _do)


def main() -> None:
    root = tk.Tk()
    try:
        style = ttk.Style()
        if "vista" in style.theme_names():
            style.theme_use("vista")
    except Exception:
        pass
    LauncherApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
