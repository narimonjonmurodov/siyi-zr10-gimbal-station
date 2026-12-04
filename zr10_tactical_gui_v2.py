#!/usr/bin/env python3
"""
SIYI ZR10 Tactical Gimbal Control (v2.33 - CMD 0x18 zoom_int + zoom_float / 10.0 Decimal Precision)
"""
import os
import sys
import time
import socket
import struct
import threading
from collections import deque

# --- 1. Configure FFmpeg RTSP options BEFORE importing cv2 for clean 1080p video & fast shutdown ---
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|timeout;1500000|rw_timeout;1500000"
)

# --- 2. Import PyQt5 BEFORE cv2 so PyQt5's Qt5 runtime loads first ---
import PyQt5
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout,
    QHBoxLayout, QSlider, QLabel, QPushButton, QGroupBox,
    QDoubleSpinBox, QStatusBar, QSizePolicy
)
from PyQt5.QtCore import Qt, QObject, QThread, pyqtSignal, pyqtSlot, QLibraryInfo
from PyQt5.QtGui import QImage, QPixmap

import cv2


# --- 3. Lock Qt platform plugin path to PyQt5 (prevents cv2/qt/plugins clash on Linux, Windows & .exe/.deb) ---
_pyqt_dir = os.path.dirname(PyQt5.__file__)
_exe_dir = os.path.dirname(os.path.abspath(sys.executable))
_meipass_dir = getattr(sys, "_MEIPASS", "")
_plugin_candidates = [
    os.path.join(_pyqt_dir, "Qt5", "plugins"),
    os.path.join(_pyqt_dir, "Qt", "plugins"),
    os.path.join(_exe_dir, "PyQt5", "Qt5", "plugins"),
    os.path.join(_exe_dir, "qt5_plugins"),
    os.path.join(_exe_dir, "plugins"),
    os.path.join(_meipass_dir, "PyQt5", "Qt5", "plugins") if _meipass_dir else "",
    QLibraryInfo.location(QLibraryInfo.PluginsPath),
]
_resolved_plugins = next(
    (p for p in _plugin_candidates if p and os.path.isdir(os.path.join(p, "platforms"))),
    None,
)
if _resolved_plugins:
    os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = _resolved_plugins
else:
    os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)

# Linux-only pure-Wayland check when X11 DISPLAY is absent (Windows uses native 'windows' plugin)
if sys.platform.startswith("linux") and not os.environ.get("QT_QPA_PLATFORM"):
    if not os.environ.get("DISPLAY") and os.environ.get("WAYLAND_DISPLAY"):
        os.environ["QT_QPA_PLATFORM"] = "wayland"


IP_ADDR = "192.168.144.25"
PORT = 37260
RTSP_URL = f"rtsp://{IP_ADDR}:8554/main.264"

CMD_AUTOFOCUS = 0x04
CMD_ATTITUDE = 0x0D
CMD_SET_ANGLE = 0x0E
CMD_SET_ZOOM = 0x0F
CMD_GET_ZOOM = 0x18

# Measured on ZR10 (gimbal fw v0.4.3): pitch field reads (true pitch - 180 deg), wrapped to +-180
PITCH_READ_OFFSET_DEG = 180.0
RANGE_TOL_DEG = 2.0
YAW_ZERO_DEADBAND_DEG = 1.0
OPTICAL_ZOOM_MIN = 1.0
OPTICAL_ZOOM_MAX = 10.0


# ==========================================
# 1. VIDEO STREAM WORKER (Low-Latency, High-Quality Passive Listener)
# ==========================================
class VideoWorker(QObject):
    update_frame = pyqtSignal(QImage)
    stream_status = pyqtSignal(str)
    stream_connected = pyqtSignal(int, int)  # width, height

    def __init__(self, rtsp_url=RTSP_URL):
        super().__init__()
        self.rtsp_url = rtsp_url
        self.running = False
        self.frame_busy = False
        self.frame_width = 1920
        self.frame_height = 1080
        self._thread = None

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self.running = True
        self._thread = threading.Thread(target=self._run, name="ZR10VideoWorker", daemon=True)
        self._thread.start()

    def _safe_emit(self, signal, *args):
        if not self.running:
            return
        try:
            signal.emit(*args)
        except RuntimeError:
            pass

    def _sleep_interruptible(self, seconds):
        steps = max(1, int(seconds / 0.1))
        for _ in range(steps):
            if not self.running:
                return False
            time.sleep(0.1)
        return self.running

    def _run(self):
        while self.running:
            self.frame_busy = False
            cap = cv2.VideoCapture(self.rtsp_url, cv2.CAP_FFMPEG)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            if not cap.isOpened():
                self._safe_emit(
                    self.stream_status,
                    "RTSP stream unavailable (camera booting or disconnected). Retrying...",
                )
                cap.release()
                if not self._sleep_interruptible(2.0):
                    return
                continue

            announced_connect = False
            while self.running and cap.isOpened():
                ret, frame = cap.read()
                if (
                    ret
                    and frame is not None
                    and frame.ndim == 3
                    and frame.shape[0] > 0
                    and frame.shape[1] > 0
                    and frame.shape[2] == 3
                ):
                    h, w, ch = frame.shape
                    self.frame_width = w
                    self.frame_height = h
                    if not announced_connect:
                        announced_connect = True
                        self._safe_emit(self.stream_connected, w, h)

                    if not self.frame_busy:
                        self.frame_busy = True
                        rgb_image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                        bytes_per_line = ch * w
                        # .copy() ensures memory safety across thread boundaries at full native resolution
                        qt_img = QImage(
                            rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888
                        ).copy()
                        self._safe_emit(self.update_frame, qt_img)
                else:
                    self._safe_emit(self.stream_status, "RTSP signal lost. Reconnecting...")
                    break

            cap.release()
            # Brief cooldown lets the ZR10 clean up stale TCP RTSP sessions (max 4 streams)
            if not self._sleep_interruptible(2.0):
                return

    def stop(self):
        self.running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.8)


# ==========================================
# 2. GIMBAL UDP WORKER (Non-Blocking, Manual GET & SDK Hardened)
# ==========================================
class GimbalWorker(QThread):
    update_zoom = pyqtSignal(float)
    update_attitude = pyqtSignal(float, float)  # yaw, pitch
    log_msg = pyqtSignal(str)

    def __init__(self, ip=IP_ADDR, port=PORT):
        super().__init__()
        self.ip = ip
        self.port = port
        self.seq = 1
        self._cond = threading.Condition()
        self._tasks = deque()
        self._active_cmd = None
        self.running = True

    def enqueue(self, task, deduplicate=False):
        with self._cond:
            if deduplicate and (
                self._active_cmd == task[0]
                or any(item[0] == task[0] for item in self._tasks)
            ):
                return
            self._tasks.append(task)
            self._cond.notify()

    def crc16(self, data):
        """CRC16-CCITT (XMODEM), poly 0x1021, init 0 - same as the manual's SDK code."""
        crc = 0
        for b in data:
            crc ^= b << 8
            for _ in range(8):
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
        return crc

    def build_request(self, cmd, data=b"", seq=None):
        use_seq = self.seq if seq is None else seq
        pkt = b"\x55\x66\x01" + struct.pack("<HH", len(data), use_seq) + bytes([cmd]) + data
        return pkt + struct.pack("<H", self.crc16(pkt))

    def _drain_socket(self, s):
        s.setblocking(False)
        try:
            while True:
                s.recvfrom(2048)
        except (BlockingIOError, ConnectionResetError, OSError):
            pass
        finally:
            s.settimeout(0.2)

    def send_packet(self, s, cmd, data=b"", min_payload=0, wait_sec=1.0, retries=1):
        self._drain_socket(s)
        for _ in range(retries + 1):
            if not self.running:
                return None
            req_seq = self.seq
            self.seq = 1 if self.seq >= 0xFFFF else self.seq + 1
            pkt = self.build_request(cmd, data=data, seq=req_seq)
            try:
                s.sendto(pkt, (self.ip, self.port))
            except OSError:
                continue

            end = time.monotonic() + wait_sec
            while time.monotonic() < end and self.running:
                try:
                    raw, addr = s.recvfrom(2048)
                except (socket.timeout, ConnectionResetError, OSError):
                    continue
                if addr[0] != self.ip or len(raw) < 10:
                    continue
                if raw[:2] != b"\x55\x66" or not (raw[2] & 0x02) or raw[7] != cmd:
                    continue
                data_len = struct.unpack("<H", raw[3:5])[0]
                if len(raw) != 10 + data_len or data_len < min_payload:
                    continue
                if self.crc16(raw[:-2]) != struct.unpack("<H", raw[-2:])[0]:
                    continue
                return raw[8:8 + data_len]
        return None

    def _pop_next_task(self, wait_sec=0.1):
        with self._cond:
            self._active_cmd = None
            if not self._tasks:
                self._cond.wait(timeout=wait_sec)
            if not self._tasks:
                return None
            task = self._tasks.popleft()
            if task[0] in ("set_angle", "set_zoom") and self._tasks:
                kept = deque()
                for item in self._tasks:
                    if item[0] == task[0]:
                        task = item
                    else:
                        kept.append(item)
                self._tasks = kept
            self._active_cmd = task[0]
            return task

    def _trigger_autofocus(self, s, frame_w=1920, frame_h=1080):
        # 1. Standard single autofocus command (CMD 0x04 with [1])
        ans = self.send_packet(s, CMD_AUTOFOCUS, bytes([1]), min_payload=1, wait_sec=1.0, retries=1)
        if ans is not None and ans[0] == 1:
            return True, "Triggered: Auto Focus (Center)"

        # 2. Point autofocus fallback at image center (CMD 0x04 with [1, cx, cy])
        w = frame_w if frame_w > 0 else 1920
        h = frame_h if frame_h > 0 else 1080
        cx = max(1, min(w, int(w // 2)))
        cy = max(1, min(h, int(h // 2)))
        ans_pt = self.send_packet(
            s, CMD_AUTOFOCUS, struct.pack("<BHH", 1, cx, cy), min_payload=1, wait_sec=1.0, retries=1
        )
        if ans_pt is not None and ans_pt[0] == 1:
            return True, f"Triggered: Auto Focus ({cx}, {cy})"

        if ans is not None or ans_pt is not None:
            return False, "Auto Focus failed: Camera returned status 0."
        return False, "Auto Focus timeout: Check power, IP, boot (~30s), or firewall."

    def run(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if os.name == "nt":
            # Disable Windows SIO_UDP_CONNRESET (WinError 10054) when camera is unreachable
            try:
                s.ioctl(0x9800000C, struct.pack("I", 0))
            except (AttributeError, OSError):
                pass
        s.settimeout(0.2)

        while self.running:
            try:
                task = self._pop_next_task(wait_sec=0.1)
                if task is None:
                    continue
                cmd_type = task[0]

                if cmd_type == "get_zoom":
                    # CMD 0x18: uint8_t zoom_int (ans[0]), uint8_t zoom_float (ans[1]) -> zoom_int + zoom_float / 10.0
                    ans = self.send_packet(s, CMD_GET_ZOOM, min_payload=2, wait_sec=1.0, retries=1)
                    if ans is not None:
                        zoom_int = ans[0]
                        zoom_float = ans[1]
                        zoom_val = round(zoom_int + zoom_float / 10.0, 1)
                        clamped_zoom = max(OPTICAL_ZOOM_MIN, min(OPTICAL_ZOOM_MAX, zoom_val))
                        self.update_zoom.emit(clamped_zoom)
                        self.log_msg.emit(f"GET: Current Zoom is {clamped_zoom:.1f}x")
                    else:
                        self.log_msg.emit("GET Zoom failed: No response from camera.")

                elif cmd_type == "get_attitude":
                    # CMD 0x0D: preserve exact decoding formula, then take integer part for yaw and pitch
                    ans = self.send_packet(s, CMD_ATTITUDE, min_payload=6, wait_sec=1.0, retries=1)
                    if ans is not None:
                        raw_yaw, raw_pitch, raw_roll = struct.unpack("<hhh", ans[:6])
                        yaw_deg = round(raw_yaw / 10.0, 1)
                        if abs(yaw_deg) <= YAW_ZERO_DEADBAND_DEG:
                            yaw_deg = 0.0
                        pitch_deg = round(
                            ((raw_pitch / 10.0 + PITCH_READ_OFFSET_DEG + 180.0) % 360.0) - 180.0, 1
                        )
                        roll_deg = round(raw_roll / 10.0, 1)

                        yaw_int = float(int(yaw_deg))
                        pitch_int = float(int(pitch_deg))
                        self.update_attitude.emit(yaw_int, pitch_int)

                        t = RANGE_TOL_DEG
                        warn = ""
                        if not (-135.0 - t <= yaw_deg <= 135.0 + t and -90.0 - t <= pitch_deg <= 25.0 + t):
                            warn = " (outside ZR10 range)"
                        self.log_msg.emit(
                            f"GET: Attitude -> Yaw: {int(yaw_int)}°, Pitch: {int(pitch_int)}° (Roll: {int(roll_deg)}°){warn}"
                        )
                    else:
                        self.log_msg.emit("GET Attitude failed: No response from camera.")

                elif cmd_type == "set_angle":
                    yaw = max(-135.0, min(135.0, float(task[1])))
                    pitch = max(-90.0, min(25.0, float(task[2])))
                    data = struct.pack("<hh", int(round(yaw * 10.0)), int(round(pitch * 10.0)))
                    ans = self.send_packet(s, CMD_SET_ANGLE, data, min_payload=4, wait_sec=1.0, retries=1)
                    if ans is not None:
                        self.log_msg.emit(f"SET: Angle applied (Yaw: {yaw:.1f}°, Pitch: {pitch:.1f}°)")
                    else:
                        self.log_msg.emit("SET Angle timeout: Check camera connection.")

                elif cmd_type == "set_zoom":
                    # CMD 0x0F: absolute zoom up to 10x optical zoom max (1.0x - 10.0x)
                    zoom = max(OPTICAL_ZOOM_MIN, min(OPTICAL_ZOOM_MAX, round(float(task[1]), 1)))
                    whole, tenth = divmod(int(round(zoom * 10.0)), 10)
                    ans = self.send_packet(s, CMD_SET_ZOOM, bytes([whole, tenth]), min_payload=1, wait_sec=1.0, retries=1)
                    if ans is not None and ans[0] == 1:
                        self.log_msg.emit(f"SET: Zoom set to {zoom:.1f}x")
                    elif ans is not None:
                        self.log_msg.emit("SET Zoom rejected by camera.")
                    else:
                        self.log_msg.emit("SET Zoom timeout: Check camera connection.")

                elif cmd_type == "autofocus":
                    fw = task[1] if len(task) > 1 else 1920
                    fh = task[2] if len(task) > 2 else 1080
                    _, msg = self._trigger_autofocus(s, fw, fh)
                    self.log_msg.emit(msg)

            except Exception as e:
                self.log_msg.emit(f"Network Error: {e}")

        s.close()

    def stop(self):
        self.running = False
        with self._cond:
            self._cond.notify_all()
        self.wait(2000)


# ==========================================
# 3. MAIN GUI (Simple & Clean Layout)
# ==========================================
class ZR10Controller(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ZR10 Tactical Gimbal & Video Station Provided By MNM")
        self.setMinimumSize(1024, 620)
        self.setStyleSheet("""
            QMainWindow { background-color: #1e1e1e; color: #ffffff; font-family: "Segoe UI", Arial, sans-serif; }
            QGroupBox { color: #4db8ff; font-weight: bold; border: 1px solid #444; border-radius: 5px; margin-top: 12px; padding-top: 8px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
            QLabel { color: #dddddd; font-weight: bold; }
            QPushButton { background-color: #007acc; color: white; border: none; padding: 8px; border-radius: 4px; font-weight: bold; }
            QPushButton:hover { background-color: #0098ff; }
            QPushButton:pressed { background-color: #005c99; }
            QPushButton#btn_get { background-color: #444444; }
            QPushButton#btn_get:hover { background-color: #555555; }
            QSlider::groove:horizontal { background: #333; height: 8px; border-radius: 4px; }
            QSlider::handle:horizontal { background: #007acc; width: 10px; height: 10px; margin: -1px 0; border-radius: 5px; }
            QDoubleSpinBox { background-color: #2d2d2d; color: #ffffff; border: 1px solid #555; padding: 4px; border-radius: 3px; }
        """)

        self._updating_ui = False
        self.init_ui()

        self.gimbal_worker = GimbalWorker()
        self.gimbal_worker.update_zoom.connect(self.on_zoom_updated)
        self.gimbal_worker.update_attitude.connect(self.on_attitude_updated)
        self.gimbal_worker.log_msg.connect(self._show_status_msg)
        self.gimbal_worker.start()

        self.video_worker = VideoWorker()
        self.video_worker.update_frame.connect(self.update_video_feed)
        self.video_worker.stream_status.connect(self.video_label.setText)
        self.video_worker.stream_connected.connect(self.on_stream_connected)
        self.video_worker.start()

    @pyqtSlot(str)
    def _show_status_msg(self, msg):
        self.status_bar.showMessage(msg, 0)

    def init_ui(self):
        main_widget = QWidget()
        main_layout = QHBoxLayout()

        # --- LEFT: VIDEO FEED ---
        video_group = QGroupBox("Live Camera Feed (Passive RTSP Listener)")
        video_layout = QVBoxLayout()
        self.video_label = QLabel("Connecting to RTSP Stream...\n(Ensure ZR10 is powered on at 192.168.144.25)")
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setStyleSheet("background-color: #000000; color: #888888; font-size: 14px;")
        self.video_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.video_label.setMinimumSize(640, 360)
        video_layout.addWidget(self.video_label)
        video_group.setLayout(video_layout)

        # --- RIGHT: CONTROLS CONTAINER ---
        controls_container = QWidget()
        controls_container.setFixedWidth(330)
        controls_layout = QVBoxLayout(controls_container)
        controls_layout.setContentsMargins(0, 0, 0, 0)

        # 1. Gimbal Control
        angle_group = QGroupBox("Gimbal Rotation (Yaw and Pitch)")
        angle_layout = QVBoxLayout()

        yaw_h = QHBoxLayout()
        yaw_h.addWidget(QLabel("Yaw:"))
        self.yaw_slider = QSlider(Qt.Horizontal)
        self.yaw_slider.setRange(-1350, 1350)
        self.yaw_spin = QDoubleSpinBox()
        self.yaw_spin.setRange(-135.0, 135.0)
        self.yaw_spin.setDecimals(1)
        self.yaw_spin.setKeyboardTracking(False)
        self.yaw_spin.setSuffix(" °")
        yaw_h.addWidget(self.yaw_slider)
        yaw_h.addWidget(self.yaw_spin)

        pitch_h = QHBoxLayout()
        pitch_h.addWidget(QLabel("Pitch:"))
        self.pitch_slider = QSlider(Qt.Horizontal)
        self.pitch_slider.setRange(-900, 250)
        self.pitch_spin = QDoubleSpinBox()
        self.pitch_spin.setRange(-90.0, 25.0)
        self.pitch_spin.setDecimals(1)
        self.pitch_spin.setKeyboardTracking(False)
        self.pitch_spin.setSuffix(" °")
        pitch_h.addWidget(self.pitch_slider)
        pitch_h.addWidget(self.pitch_spin)

        angle_btns = QHBoxLayout()
        self.btn_get_angle = QPushButton("⬇ GET Angle")
        self.btn_get_angle.setObjectName("btn_get")
        self.btn_set_angle = QPushButton("⬆ SET Angle")
        angle_btns.addWidget(self.btn_get_angle)
        angle_btns.addWidget(self.btn_set_angle)

        angle_layout.addLayout(yaw_h)
        angle_layout.addLayout(pitch_h)
        angle_layout.addLayout(angle_btns)
        angle_group.setLayout(angle_layout)

        # 2. Zoom Control
        zoom_group = QGroupBox("Optical Zoom")
        zoom_layout = QVBoxLayout()

        zoom_h = QHBoxLayout()
        zoom_h.addWidget(QLabel("Zoom (1x-10x):"))
        self.zoom_slider = QSlider(Qt.Horizontal)
        self.zoom_slider.setRange(10, 100)
        self.zoom_spin = QDoubleSpinBox()
        self.zoom_spin.setRange(1.0, 10.0)
        self.zoom_spin.setDecimals(1)
        self.zoom_spin.setSingleStep(0.5)
        self.zoom_spin.setKeyboardTracking(False)
        self.zoom_spin.setSuffix(" x")
        zoom_h.addWidget(self.zoom_slider)
        zoom_h.addWidget(self.zoom_spin)

        zoom_btns = QHBoxLayout()
        self.btn_get_zoom = QPushButton("⬇ GET Zoom")
        self.btn_get_zoom.setObjectName("btn_get")
        self.btn_set_zoom = QPushButton("⬆ SET Zoom")
        zoom_btns.addWidget(self.btn_get_zoom)
        zoom_btns.addWidget(self.btn_set_zoom)

        zoom_layout.addLayout(zoom_h)
        zoom_layout.addLayout(zoom_btns)
        zoom_group.setLayout(zoom_layout)

        # 3. Focus Control
        actions_group = QGroupBox("Camera Focus")
        actions_layout = QVBoxLayout()
        self.btn_focus = QPushButton("🎯 TRIGGER AUTO FOCUS")
        self.btn_focus.setStyleSheet("padding: 14px; font-size: 13px;")
        actions_layout.addWidget(self.btn_focus)
        actions_group.setLayout(actions_layout)

        controls_layout.addWidget(angle_group)
        controls_layout.addWidget(zoom_group)
        controls_layout.addWidget(actions_group)
        controls_layout.addStretch()

        main_layout.addWidget(video_group, 1)
        main_layout.addWidget(controls_container)

        main_widget.setLayout(main_layout)
        self.setCentralWidget(main_widget)

        # --- STATUS BAR ---
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage("Ready. Use GET / SET / Auto Focus controls manually.", 0)

        # --- BIND UI ELEMENTS ---
        self.yaw_slider.valueChanged.connect(lambda v: self._sync_spin(self.yaw_spin, round(v / 10.0, 1)))
        self.pitch_slider.valueChanged.connect(lambda v: self._sync_spin(self.pitch_spin, round(v / 10.0, 1)))
        self.zoom_slider.valueChanged.connect(lambda v: self._sync_spin(self.zoom_spin, round(v / 10.0, 1)))
        self.yaw_spin.valueChanged.connect(lambda v: self._sync_slider(self.yaw_slider, v))
        self.pitch_spin.valueChanged.connect(lambda v: self._sync_slider(self.pitch_slider, v))
        self.zoom_spin.valueChanged.connect(lambda v: self._sync_slider(self.zoom_slider, v))

        self.btn_get_angle.clicked.connect(self._request_get_angle)
        self.btn_set_angle.clicked.connect(self._send_set_angle)
        self.btn_get_zoom.clicked.connect(self._request_get_zoom)
        self.btn_set_zoom.clicked.connect(self._send_set_zoom)
        self.btn_focus.clicked.connect(self._send_autofocus)

    def _sync_spin(self, spin, val):
        if self._updating_ui or spin.signalsBlocked():
            return
        spin.blockSignals(True)
        try:
            spin.setValue(float(val))
        finally:
            spin.blockSignals(False)

    def _sync_slider(self, slider, val):
        if self._updating_ui or slider.signalsBlocked():
            return
        slider.blockSignals(True)
        try:
            slider.setValue(int(round(float(val) * 10.0)))
        finally:
            slider.blockSignals(False)

    def _request_get_angle(self):
        self.status_bar.showMessage("Requesting Angle (0x0D)...", 0)
        self.gimbal_worker.enqueue(("get_attitude",), deduplicate=True)

    def _request_get_zoom(self):
        self.status_bar.showMessage("Requesting Zoom (0x18)...", 0)
        self.gimbal_worker.enqueue(("get_zoom",), deduplicate=True)

    def _send_set_angle(self):
        self.yaw_spin.interpretText()
        self.pitch_spin.interpretText()
        yaw = float(self.yaw_spin.value())
        pitch = float(self.pitch_spin.value())
        self.status_bar.showMessage(f"Sending Angle (Yaw: {yaw:.1f}°, Pitch: {pitch:.1f}°)...", 0)
        self.gimbal_worker.enqueue(("set_angle", yaw, pitch))

    def _send_set_zoom(self):
        self.zoom_spin.interpretText()
        zoom = float(self.zoom_spin.value())
        self.status_bar.showMessage(f"Sending Zoom ({zoom:.1f}x)...", 0)
        self.gimbal_worker.enqueue(("set_zoom", zoom))

    def _send_autofocus(self):
        self.status_bar.showMessage("Triggering Auto Focus (0x04)...", 0)
        self.gimbal_worker.enqueue(
            ("autofocus", self.video_worker.frame_width, self.video_worker.frame_height),
            deduplicate=True,
        )

    @pyqtSlot(int, int)
    def on_stream_connected(self, width, height):
        self.status_bar.showMessage(f"RTSP Connected ({width}x{height}). Ready for GET / SET / Auto Focus.", 0)

    @pyqtSlot(QImage)
    def update_video_feed(self, image):
        try:
            if not self.video_worker.running or image.isNull():
                return
            target_size = self.video_label.size()
            if target_size.width() <= 0 or target_size.height() <= 0:
                return
            pixmap = QPixmap.fromImage(image)
            scaled_pixmap = pixmap.scaled(target_size, Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.video_label.setPixmap(scaled_pixmap)
        finally:
            self.video_worker.frame_busy = False

    @pyqtSlot(float, float)
    def on_attitude_updated(self, yaw, pitch):
        self._updating_ui = True
        widgets = (self.yaw_spin, self.pitch_spin, self.yaw_slider, self.pitch_slider)
        try:
            for w in widgets:
                w.blockSignals(True)
            for sp in (self.yaw_spin, self.pitch_spin):
                sp.clearFocus()
                if sp.lineEdit() is not None:
                    sp.lineEdit().deselect()
            yaw_int_val = float(int(yaw))
            pitch_int_val = float(int(pitch))
            self.yaw_spin.setValue(yaw_int_val)
            self.yaw_slider.setValue(int(round(yaw_int_val * 10.0)))
            self.pitch_spin.setValue(pitch_int_val)
            self.pitch_slider.setValue(int(round(pitch_int_val * 10.0)))
        finally:
            for w in widgets:
                w.blockSignals(False)
                w.update()
            self._updating_ui = False

    @pyqtSlot(float)
    def on_zoom_updated(self, zoom):
        clamped_zoom = max(OPTICAL_ZOOM_MIN, min(OPTICAL_ZOOM_MAX, round(float(zoom), 1)))
        self._updating_ui = True
        widgets = (self.zoom_spin, self.zoom_slider)
        try:
            for w in widgets:
                w.blockSignals(True)
            self.zoom_spin.clearFocus()
            if self.zoom_spin.lineEdit() is not None:
                self.zoom_spin.lineEdit().deselect()
            self.zoom_spin.setValue(clamped_zoom)
            self.zoom_slider.setValue(int(round(clamped_zoom * 10.0)))
        finally:
            for w in widgets:
                w.blockSignals(False)
                w.update()
            self._updating_ui = False

    def closeEvent(self, event):
        self.video_worker.running = False
        self.gimbal_worker.running = False
        self.video_worker.stop()
        self.gimbal_worker.stop()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = ZR10Controller()
    window.show()
    sys.exit(app.exec_())
