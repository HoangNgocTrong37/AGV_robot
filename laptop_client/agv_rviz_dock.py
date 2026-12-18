#!/usr/bin/env python3
"""
AGV Companion Control Panel for RViz (synced with Pi Web Control Center at http://192.168.1.161:8080).
Provides identical controls to the Web Map right beside RViz:
  - Mode Switcher: Navigation (NAV) <-> SLAM (Quet Map)
  - 1-click Auto-Localize (Tu dinh vi)
  - Save Map (.pgm/.yaml) & Lidar ON/OFF toggle
  - Emergency STOP / Cancel Goal (Space)
  - Live Hardware Health panel (Arduino Nano, Lidar, INA219, Pi 3, Costmap)
  - Manual WASD / Button Teleop
"""

import json
import os
import sys
import threading
import urllib.request
import webbrowser

from PyQt5 import QtCore, QtGui, QtWidgets

PI_URL = os.environ.get("AGV_WEB_URL", "http://192.168.1.161:8080")


def http_json(path, payload=None, timeout=15):
    url = PI_URL + path
    if payload is not None:
        req = urllib.request.Request(
            url,
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
    else:
        req = urllib.request.Request(url, method="GET")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


class AgvControlDock(QtWidgets.QWidget):
    state_ready = QtCore.pyqtSignal(dict)
    msg_ready = QtCore.pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("AGV Control Panel (RViz + Web Sync)")
        self.resize(340, 680)
        self.move(1150, 40)
        self.setStyleSheet("""
            QWidget { background-color: #0f172a; color: #e2e8f0; font-size: 12px; }
            QGroupBox { border: 1px solid #334155; border-radius: 8px; margin-top: 10px; padding: 8px; font-weight: bold; color: #94a3b8; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            QPushButton { background-color: #334155; color: #f8fafc; border: 1px solid #475569; border-radius: 6px; padding: 8px; font-weight: bold; }
            QPushButton:hover { background-color: #475569; }
            QPushButton#navBtn { background-color: #7c3aed; border-color: #c4b5fd; }
            QPushButton#slamBtn { background-color: #059669; border-color: #6ee7b7; }
            QPushButton#autoBtn { background-color: #0284c7; border-color: #7dd3fc; }
            QPushButton#saveBtn { background-color: #d97706; border-color: #fcd34d; }
            QPushButton#stopBtn { background-color: #dc2626; border-color: #f87171; padding: 11px; font-size: 13px; }
            QLabel#statusMsg { color: #38bdf8; background-color: #1e293b; border-radius: 6px; padding: 6px; }
        """)

        self.last_state = None
        self.cur_cmd = (0.0, 0.0)
        self.cmd_timer = QtCore.QTimer(self)
        self.cmd_timer.timeout.connect(self._send_held_cmd)

        root = QtWidgets.QVBoxLayout(self)
        root.setSpacing(8)

        # Header status
        self.lbl_mode = QtWidgets.QLabel("Mode: Đang kết nối Pi...")
        self.lbl_mode.setStyleSheet("font-size: 13px; font-weight: bold; color: #e9d5ff;")
        self.lbl_nav = QtWidgets.QLabel("Nav: -- | Pose: --")
        self.lbl_nav.setStyleSheet("color: #cbd5e1;")
        root.addWidget(self.lbl_mode)
        root.addWidget(self.lbl_nav)

        # Mode & Map controls
        g_mode = QtWidgets.QGroupBox("Chế độ & Bản đồ")
        lm = QtWidgets.QVBoxLayout(g_mode)
        row_m = QtWidgets.QHBoxLayout()
        b_nav = QtWidgets.QPushButton("🎯 Tự hành (NAV)")
        b_nav.setObjectName("navBtn")
        b_nav.clicked.connect(lambda: self.run_async("/api/mode", {"mode": "nav"}, "Đang chuyển sang NAV..."))
        b_slam = QtWidgets.QPushButton("🗺️ Quét Map (SLAM)")
        b_slam.setObjectName("slamBtn")
        b_slam.clicked.connect(lambda: self.run_async("/api/mode", {"mode": "slam"}, "Đang chuyển sang SLAM..."))
        row_m.addWidget(b_nav)
        row_m.addWidget(b_slam)
        lm.addLayout(row_m)

        b_auto = QtWidgets.QPushButton("🧭 Tự định vị (Auto-Localize)")
        b_auto.setObjectName("autoBtn")
        b_auto.clicked.connect(lambda: self.run_async("/api/auto_localize", {}, "Đang tự khớp Lidar với bản đồ..."))
        lm.addWidget(b_auto)

        row_s = QtWidgets.QHBoxLayout()
        b_save = QtWidgets.QPushButton("💾 Lưu Map")
        b_save.setObjectName("saveBtn")
        b_save.clicked.connect(lambda: self.run_async("/api/save_map", {}, "Đang lưu bản đồ..."))
        b_lidar = QtWidgets.QPushButton("📡 Bật/Tắt Lidar")
        b_lidar.clicked.connect(self.toggle_lidar)
        row_s.addWidget(b_save)
        row_s.addWidget(b_lidar)
        lm.addLayout(row_s)

        b_stop = QtWidgets.QPushButton("⛔ HỦY ĐÍCH / DỪNG KHẨN CẤP (Space)")
        b_stop.setObjectName("stopBtn")
        b_stop.clicked.connect(self.cancel_and_stop)
        lm.addWidget(b_stop)

        self.lbl_msg = QtWidgets.QLabel("Dùng nút '2D Nav Goal' trên thanh RViz để chọn đích.")
        self.lbl_msg.setObjectName("statusMsg")
        self.lbl_msg.setWordWrap(True)
        lm.addWidget(self.lbl_msg)
        root.addWidget(g_mode)

        # Hardware Health panel
        g_hw = QtWidgets.QGroupBox("Trạng thái linh kiện")
        lhw = QtWidgets.QVBoxLayout(g_hw)
        self.hw_labels = {}
        for key, title in [
            ("nano", "Arduino Nano"),
            ("lidar", "Lidar LDS-006"),
            ("ina", "INA219"),
            ("pi", "Raspberry Pi 3"),
            ("nav", "Local Costmap"),
        ]:
            lbl = QtWidgets.QLabel(title + ": --")
            lbl.setStyleSheet("background: #1e293b; border-radius: 4px; padding: 5px;")
            self.hw_labels[key] = lbl
            lhw.addWidget(lbl)
        root.addWidget(g_hw)

        # Manual Teleop D-Pad
        g_tel = QtWidgets.QGroupBox("Lái tay (giữ nút hoặc W/A/S/D)")
        grid = QtWidgets.QGridLayout(g_tel)
        btns = [
            ("▲ Tiến (W)", 0, 1, 0.18, 0.0),
            ("◀ Trái (A)", 1, 0, 0.0, 0.70),
            ("■ STOP", 1, 1, 0.0, 0.0),
            ("▶ Phải (D)", 1, 2, 0.0, -0.70),
            ("▼ Lùi (S)", 2, 1, -0.18, 0.0),
        ]
        for text, r, c, v, w in btns:
            b = QtWidgets.QPushButton(text)
            if v == 0.0 and w == 0.0:
                b.clicked.connect(self.cancel_and_stop)
            else:
                b.pressed.connect(lambda v=v, w=w: self.start_move(v, w))
                b.released.connect(self.stop_move)
            grid.addWidget(b, r, c)
        root.addWidget(g_tel)

        # Open Web Map shortcut
        b_web = QtWidgets.QPushButton("🌐 Mở Web Map (" + PI_URL + ")")
        b_web.clicked.connect(lambda: webbrowser.open(PI_URL))
        root.addWidget(b_web)

        self.state_ready.connect(self.update_ui)
        self.msg_ready.connect(self.lbl_msg.setText)

        # Background polling thread (4 Hz)
        self.running = True
        threading.Thread(target=self._poll_loop, daemon=True).start()

    def _poll_loop(self):
        while self.running:
            try:
                st = http_json("/api/state?map_seq=999999999", timeout=2)
                self.state_ready.emit(st)
            except Exception:
                self.state_ready.emit({"offline": True})
            QtCore.QThread.msleep(350)

    def run_async(self, path, payload, pending_msg):
        self.lbl_msg.setText(pending_msg)
        def worker():
            try:
                res = http_json(path, payload, timeout=20)
                self.msg_ready.emit(res.get("msg") or res.get("path") or ("OK" if res.get("ok") else str(res)))
            except Exception as exc:
                self.msg_ready.emit("Lỗi kết nối Pi: " + str(exc))
        threading.Thread(target=worker, daemon=True).start()

    def toggle_lidar(self):
        is_on = bool(self.last_state and self.last_state.get("hw", {}).get("lidar", {}).get("st") == "OK")
        self.run_async("/api/lidar", {"on": not is_on}, "Đang tắt Lidar..." if is_on else "Đang bật Lidar...")

    def cancel_and_stop(self):
        self.stop_move()
        self.run_async("/api/cancel", {}, "Đã hủy đích & dừng khẩn cấp!")

    def start_move(self, v, w):
        self.cur_cmd = (v, w)
        self._send_held_cmd()
        self.cmd_timer.start(120)

    def stop_move(self):
        self.cmd_timer.stop()
        self.cur_cmd = (0.0, 0.0)
        threading.Thread(target=lambda: self._safe_cmd(0.0, 0.0), daemon=True).start()

    def _send_held_cmd(self):
        v, w = self.cur_cmd
        threading.Thread(target=lambda: self._safe_cmd(v, w), daemon=True).start()

    def _safe_cmd(self, v, w):
        try:
            http_json("/api/cmd", {"v": v, "w": w}, timeout=1)
        except Exception:
            pass

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        k = event.key()
        if k == QtCore.Qt.Key_Space:
            self.cancel_and_stop()
        elif k in (QtCore.Qt.Key_W, QtCore.Qt.Key_Up):
            self.start_move(0.18, 0.0)
        elif k in (QtCore.Qt.Key_S, QtCore.Qt.Key_Down):
            self.start_move(-0.18, 0.0)
        elif k in (QtCore.Qt.Key_A, QtCore.Qt.Key_Left):
            self.start_move(0.0, 0.70)
        elif k in (QtCore.Qt.Key_D, QtCore.Qt.Key_Right):
            self.start_move(0.0, -0.70)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() in (
            QtCore.Qt.Key_W, QtCore.Qt.Key_S, QtCore.Qt.Key_A, QtCore.Qt.Key_D,
            QtCore.Qt.Key_Up, QtCore.Qt.Key_Down, QtCore.Qt.Key_Left, QtCore.Qt.Key_Right,
        ):
            self.stop_move()

    def update_ui(self, s):
        if s.get("offline"):
            self.lbl_mode.setText("Mode: MẤT KẾT NỐI PI (" + PI_URL + ")")
            return
        self.last_state = s
        mode_txt = "QUÉT MAP (SLAM)" if s["mode"] == "slam" else "TỰ HÀNH (NAV)"
        self.lbl_mode.setText("Chế độ: " + mode_txt)
        p = s["pose"]
        self.lbl_nav.setText("Nav: %s | (%.2f, %.2f)m, %.0f°" % (
            s["nav_status"], p["x"], p["y"], p["yaw"] * 57.2958
        ))

        hw = s.get("hw", {})
        def fmt(label, detail, st):
            col = "#34d399" if st == "OK" else ("#fbbf24" if st == "WARN" else "#f87171")
            return f"<b>{label}</b>: {detail}  <span style='color:{col};font-weight:bold'>[{st}]</span>"

        if "nano" in hw:
            n = hw["nano"]
            self.hw_labels["nano"].setText(fmt("Nano", f"{n['hz']}Hz | L:{n['encL']} R:{n['encR']}", n["st"]))
        if "lidar" in hw:
            l = hw["lidar"]
            self.hw_labels["lidar"].setText(fmt("Lidar", f"{l['hz']}Hz | {l['pts']}/360 tia", l["st"]))
        if "ina" in hw:
            i = hw["ina"]
            self.hw_labels["ina"].setText(fmt("INA219", f"{i['v']:.2f}V | {i['ma']:.0f}mA", i["st"]))
        if "pi" in hw:
            pi = hw["pi"]
            self.hw_labels["pi"].setText(fmt("Pi 3", f"{pi['temp']}°C | RAM {pi['ram']}% | {pi['ip']}", pi["st"]))
        if "nav" in hw:
            nv = hw["nav"]
            self.hw_labels["nav"].setText(fmt("Costmap", f"{nv['lethal']} vật cản | {nv['inflated']} ô né", nv["st"]))

    def closeEvent(self, event):
        self.running = False
        self.cmd_timer.stop()
        super().closeEvent(event)


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    w = AgvControlDock()
    w.show()
    sys.exit(app.exec_())
