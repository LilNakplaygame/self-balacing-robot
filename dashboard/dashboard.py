"""
DASHBOARD ĐIỀU KHIỂN & TUNE PID THỜI GIAN THỰC CHO XE CÂN BẰNG
Kiến trúc: Dashboard (PC Python Tkinter) <-> TCP Socket <-> ESP32 Gateway <-> UART <-> STM32F103
Tiêu chuẩn: Zero-dependency (dùng Canvas Scope thuần), mượt mà, an toàn.
"""

import os
import csv
import json
import socket
import threading
from collections import deque
from datetime import datetime
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox

DEFAULT_PORT = 12346
PRESET_FILE = "pid_presets.json"

def get_local_ip():
    """Lấy địa chỉ IP nội mạng của máy tính để người dùng điền vào ESP32."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


class RealtimeScope(ttk.LabelFrame):
    """Dao động ký thời gian thực vẽ trên Tkinter Canvas (Zero-dependency, 30 FPS)."""
    def __init__(self, parent, width=540, height=220, max_points=120):
        super().__init__(parent, text=" 📊 Dao Động Ký Thời Gian Thực (Real-time Scope) ", padding=5)
        self.width = width
        self.height = height
        self.max_points = max_points

        # Data buffers
        self.data_pitch = deque(maxlen=max_points)
        self.data_target = deque(maxlen=max_points)
        self.data_pwm = deque(maxlen=max_points)

        self.is_paused = False
        self.y_range = 25.0  # Mặc định hiển thị từ -25 độ đến +25 độ

        # UI Canvas
        self.canvas = tk.Canvas(self, width=self.width, height=self.height, bg="#181a1f", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)

        # Control bar under scope
        ctrl_bar = ttk.Frame(self)
        ctrl_bar.pack(fill=tk.X, padx=2, pady=2)

        self.var_show_pitch = tk.BooleanVar(value=True)
        self.var_show_target = tk.BooleanVar(value=True)
        self.var_show_pwm = tk.BooleanVar(value=False)

        chk_pitch = tk.Checkbutton(ctrl_bar, text="Pitch (Vàng)", variable=self.var_show_pitch,
                                   fg="#f1c40f", selectcolor="#181a1f", font=("Segoe UI", 9, "bold"))
        chk_pitch.pack(side=tk.LEFT, padx=4)

        chk_tgt = tk.Checkbutton(ctrl_bar, text="Target (Xanh lục)", variable=self.var_show_target,
                                 fg="#2ecc71", selectcolor="#181a1f", font=("Segoe UI", 9, "bold"))
        chk_tgt.pack(side=tk.LEFT, padx=4)

        chk_pwm = tk.Checkbutton(ctrl_bar, text="PWM% (Xanh lam)", variable=self.var_show_pwm,
                                 fg="#3498db", selectcolor="#181a1f", font=("Segoe UI", 9, "bold"))
        chk_pwm.pack(side=tk.LEFT, padx=4)

        self.btn_pause = ttk.Button(ctrl_bar, text="Tạm dừng Sóng", command=self.toggle_pause, width=13)
        self.btn_pause.pack(side=tk.RIGHT, padx=4)

        btn_clear = ttk.Button(ctrl_bar, text="Xóa Sóng", command=self.clear_data, width=10)
        btn_clear.pack(side=tk.RIGHT, padx=4)

        # Thang đo
        ttk.Label(ctrl_bar, text="Thang đo:").pack(side=tk.RIGHT, padx=(10, 2))
        self.cmb_scale = ttk.Combobox(ctrl_bar, values=["±15°", "±25°", "±45°"], width=6, state="readonly")
        self.cmb_scale.set("±25°")
        self.cmb_scale.bind("<<ComboboxSelected>>", self._on_scale_change)
        self.cmb_scale.pack(side=tk.RIGHT, padx=2)

        self.redraw()

    def _on_scale_change(self, event=None):
        val = self.cmb_scale.get()
        if "15" in val:
            self.y_range = 15.0
        elif "45" in val:
            self.y_range = 45.0
        else:
            self.y_range = 25.0
        self.redraw()

    def toggle_pause(self):
        self.is_paused = not self.is_paused
        self.btn_pause.config(text="Tiếp tục Sóng" if self.is_paused else "Tạm dừng Sóng")

    def clear_data(self):
        self.data_pitch.clear()
        self.data_target.clear()
        self.data_pwm.clear()
        self.redraw()

    def append_sample(self, pitch, target, pwm_ratio):
        if not self.is_paused:
            self.data_pitch.append(pitch)
            self.data_target.append(target)
            self.data_pwm.append(pwm_ratio)

    def redraw(self):
        self.canvas.delete("all")
        w = self.canvas.winfo_width()
        h = self.canvas.winfo_height()
        if w < 10:
            w = self.width
        if h < 10:
            h = self.height

        mid_y = h / 2.0

        # Lưới tọa độ
        # Đường 0 độ (Center line)
        self.canvas.create_line(0, mid_y, w, mid_y, fill="#3e4451", width=1, dash=(4, 4))
        self.canvas.create_text(25, mid_y - 8, text="0.0°", fill="#abb2bf", font=("Consolas", 8))

        # Đường + và - cận thang đo
        top_y = mid_y - (self.y_range / self.y_range) * (mid_y - 15)
        bot_y = mid_y + (self.y_range / self.y_range) * (mid_y - 15)
        self.canvas.create_line(0, top_y, w, top_y, fill="#2c313a", width=1, dash=(2, 4))
        self.canvas.create_line(0, bot_y, w, bot_y, fill="#2c313a", width=1, dash=(2, 4))
        self.canvas.create_text(28, top_y + 8, text=f"+{self.y_range:.0f}°", fill="#5c6370", font=("Consolas", 8))
        self.canvas.create_text(28, bot_y - 8, text=f"-{self.y_range:.0f}°", fill="#5c6370", font=("Consolas", 8))

        # Vẽ các chuỗi dữ liệu
        n = len(self.data_pitch)
        if n < 2:
            return

        dx = w / float(self.max_points - 1)
        start_x = w - (n - 1) * dx

        def val_to_y(val, max_val):
            # clamp
            v = max(-max_val, min(max_val, val))
            return mid_y - (v / max_val) * (mid_y - 15)

        # 1. Đường PWM (nếu bật)
        if self.var_show_pwm.get() and len(self.data_pwm) >= 2:
            pts_pwm = []
            for i, p in enumerate(self.data_pwm):
                x = start_x + i * dx
                y = val_to_y(p * self.y_range, self.y_range)
                pts_pwm.extend([x, y])
            if len(pts_pwm) >= 4:
                self.canvas.create_line(*pts_pwm, fill="#3498db", width=1, smooth=True)

        # 2. Đường Target
        if self.var_show_target.get() and len(self.data_target) >= 2:
            pts_tgt = []
            for i, t in enumerate(self.data_target):
                x = start_x + i * dx
                y = val_to_y(t, self.y_range)
                pts_tgt.extend([x, y])
            if len(pts_tgt) >= 4:
                self.canvas.create_line(*pts_tgt, fill="#2ecc71", width=2, smooth=True)

        # 3. Đường Pitch
        if self.var_show_pitch.get() and len(self.data_pitch) >= 2:
            pts_pitch = []
            for i, p in enumerate(self.data_pitch):
                x = start_x + i * dx
                y = val_to_y(p, self.y_range)
                pts_pitch.extend([x, y])
            if len(pts_pitch) >= 4:
                self.canvas.create_line(*pts_pitch, fill="#f1c40f", width=2, smooth=True)


class XeCanBangDashboard:
    def __init__(self, root):
        self.root = root
        self.root.title("Xe Cân Bằng - Advanced Telemetry & Realtime PID Tuner")
        self.root.geometry("1100x740")
        self.root.minsize(980, 680)

        # Trạng thái mạng
        self.server_socket = None
        self.client_socket = None
        self.server_running = False
        self.client_connected = False
        self.listen_port = DEFAULT_PORT

        # Trạng thái ghi file log
        self.is_logging = False
        self.log_file = None
        self.csv_writer = None
        self.log_filename = ""
        self.sample_count = 0

        # Trạng thái điều khiển & thông số tức thời
        self.current_cmd = "STOP"
        self.latest_pitch = 0.0
        self.latest_target = 0.0
        self.latest_gyro = 0.0
        self.latest_speed_l = 0.0
        self.latest_speed_r = 0.0
        self.latest_pwm_l = 0
        self.latest_pwm_r = 0
        self.is_robot_safe = True

        self.setup_ui()
        self.bind_keyboard_shortcuts()
        self.start_server()

        # Bắt đầu vòng lặp vẽ đồ thị định kỳ 30 FPS
        self.root.after(33, self._ui_update_loop)

    def setup_ui(self):
        # Top Frame: Network Status
        top_frame = ttk.Frame(self.root, padding=6)
        top_frame.pack(fill=tk.X, padx=8, pady=2)

        local_ip = get_local_ip()
        self.lbl_ip = ttk.Label(top_frame, text=f"IP Máy tính (PC IP): {local_ip}  |  Port: {self.listen_port}",
                                font=("Consolas", 10, "bold"), foreground="#0066cc")
        self.lbl_ip.pack(side=tk.LEFT, padx=5)

        self.lbl_status = ttk.Label(top_frame, text="Trạng thái: Đang chờ ESP32 kết nối...",
                                    font=("Segoe UI", 10, "bold"), foreground="#e67e22")
        self.lbl_status.pack(side=tk.RIGHT, padx=10)

        # Chia layout chính: Cột trái (Scope + Telemetry + Log) và Cột phải (PID Tuner + Controls)
        main_pane = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        main_pane.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)

        left_frame = ttk.Frame(main_pane)
        right_frame = ttk.Frame(main_pane)
        main_pane.add(left_frame, weight=3)
        main_pane.add(right_frame, weight=2)

        # =========================================================================
        # CỘT TRÁI: REAL-TIME SCOPE & TELEMETRY TỨC THỜI & TERMINAL
        # =========================================================================

        # 1. Realtime Scope
        self.scope = RealtimeScope(left_frame, width=540, height=220)
        self.scope.pack(fill=tk.BOTH, expand=True, padx=4, pady=2)

        # 2. Telemetry Quick Readout Bar
        telem_frame = ttk.LabelFrame(left_frame, text=" ⚡ Giá Trị Tức Thời (Real-time Telemetry) ", padding=6)
        telem_frame.pack(fill=tk.X, padx=4, pady=3)

        row_telem = ttk.Frame(telem_frame)
        row_telem.pack(fill=tk.X)

        self.lbl_val_pitch = ttk.Label(row_telem, text="Pitch: 0.00°", font=("Consolas", 11, "bold"), foreground="#f1c40f")
        self.lbl_val_pitch.pack(side=tk.LEFT, expand=True)

        self.lbl_val_gyro = ttk.Label(row_telem, text="Gyro: 0.0 dps", font=("Consolas", 10))
        self.lbl_val_gyro.pack(side=tk.LEFT, expand=True)

        self.lbl_val_speed = ttk.Label(row_telem, text="RPM: 0.0 | 0.0", font=("Consolas", 10))
        self.lbl_val_speed.pack(side=tk.LEFT, expand=True)

        self.lbl_val_pwm = ttk.Label(row_telem, text="PWM: 0 | 0", font=("Consolas", 10))
        self.lbl_val_pwm.pack(side=tk.LEFT, expand=True)

        self.lbl_val_state = ttk.Label(row_telem, text="STANDBY", font=("Segoe UI", 10, "bold"), foreground="#2ecc71")
        self.lbl_val_state.pack(side=tk.LEFT, expand=True)

        # 3. Terminal Monitor
        term_frame = ttk.LabelFrame(left_frame, text=" 📜 Terminal Monitor & Logs ", padding=4)
        term_frame.pack(fill=tk.BOTH, expand=True, padx=4, pady=3)

        self.txt_monitor = scrolledtext.ScrolledText(term_frame, wrap=tk.WORD, height=8,
                                                     font=("Consolas", 9), bg="#1e1e1e", fg="#00ff66")
        self.txt_monitor.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)

        bot_term = ttk.Frame(term_frame)
        bot_term.pack(fill=tk.X, pady=2)

        self.var_autoscroll = tk.BooleanVar(value=True)
        chk_scroll = ttk.Checkbutton(bot_term, text="Tự động cuộn", variable=self.var_autoscroll)
        chk_scroll.pack(side=tk.LEFT, padx=5)

        btn_clear = ttk.Button(bot_term, text="Xóa màn hình", command=self.clear_monitor)
        btn_clear.pack(side=tk.RIGHT, padx=5)

        # 4. Ghi CSV
        log_bar = ttk.Frame(left_frame)
        log_bar.pack(fill=tk.X, padx=4, pady=3)

        self.btn_log = tk.Button(log_bar, text="● BẮT ĐẦU GHI CSV", font=("Segoe UI", 9, "bold"),
                                 bg="#3498db", fg="white", width=18, command=self.toggle_logging)
        self.btn_log.pack(side=tk.LEFT, padx=3)

        btn_open = ttk.Button(log_bar, text="Mở thư mục logs", command=self.open_logs_folder)
        btn_open.pack(side=tk.LEFT, padx=3)

        self.lbl_log_status = ttk.Label(log_bar, text="Chưa bật ghi file log.", font=("Segoe UI", 9, "italic"))
        self.lbl_log_status.pack(side=tk.LEFT, padx=8)

        # =========================================================================
        # CỘT PHẢI: BẢNG TUNE PID & ĐIỀU KHIỂN ROBOT
        # =========================================================================

        # Tab notebook cho Tuning và Control
        nb = ttk.Notebook(right_frame)
        nb.pack(fill=tk.BOTH, expand=True, padx=4, pady=2)

        tab_tune = ttk.Frame(nb, padding=8)
        tab_ctrl = ttk.Frame(nb, padding=8)
        nb.add(tab_tune, text=" 🎛️ Tune PID ")
        nb.add(tab_ctrl, text=" 🕹️ Điều Khiển & Phím Tắt ")

        self._setup_pid_tuning_tab(tab_tune)
        self._setup_motion_control_tab(tab_ctrl)

    def _setup_pid_tuning_tab(self, parent):
        """Khung điều chỉnh PID thời gian thực."""
        # --- Khối 1: Vòng trong (Inner Balance Loop) ---
        inner_box = ttk.LabelFrame(parent, text=" 1. Vòng Trong (Balance PD - 200Hz) ", padding=8)
        inner_box.pack(fill=tk.X, pady=4)

        # Kp
        self.var_in_kp = tk.DoubleVar(value=6.5)
        self._create_slider_spinbox(inner_box, "Kp (Góc):", self.var_in_kp, 0.0, 30.0, 0.1, 0)

        # Ki
        self.var_in_ki = tk.DoubleVar(value=0.0)
        self._create_slider_spinbox(inner_box, "Ki (Góc):", self.var_in_ki, 0.0, 5.0, 0.01, 1)

        # Kd
        self.var_in_kd = tk.DoubleVar(value=0.20)
        self._create_slider_spinbox(inner_box, "Kd (Gyro):", self.var_in_kd, 0.0, 1.5, 0.01, 2)

        # Điểm 0 cơ khí (Zero Offset)
        self.var_zero_offset = tk.DoubleVar(value=0.0)
        self._create_slider_spinbox(inner_box, "Zero Offset (°):", self.var_zero_offset, -8.0, 8.0, 0.05, 3)

        btn_row_in = ttk.Frame(inner_box)
        btn_row_in.grid(row=4, column=0, columnspan=3, pady=6, sticky="ew")

        btn_send_in = tk.Button(btn_row_in, text="📤 ÁP DỤNG VÒNG TRONG", bg="#27ae60", fg="white",
                                font=("Segoe UI", 9, "bold"), command=self.send_inner_pid)
        btn_send_in.pack(side=tk.LEFT, padx=4, expand=True, fill=tk.X)

        btn_calib_zero = tk.Button(btn_row_in, text="🎯 Zero Calib (Lấy góc hiện tại)", bg="#8e44ad", fg="white",
                                   font=("Segoe UI", 9, "bold"), command=self.calibrate_zero_point)
        btn_calib_zero.pack(side=tk.RIGHT, padx=4, expand=True, fill=tk.X)

        # --- Khối 2: Vòng ngoài (Outer Speed Loop) ---
        outer_box = ttk.LabelFrame(parent, text=" 2. Vòng Ngoài (Speed PI - 20Hz) ", padding=8)
        outer_box.pack(fill=tk.X, pady=4)

        # Speed Kp
        self.var_out_kp = tk.DoubleVar(value=0.0)
        self._create_slider_spinbox(outer_box, "Kp (Vận tốc):", self.var_out_kp, 0.0, 0.30, 0.005, 0)

        # Speed Ki
        self.var_out_ki = tk.DoubleVar(value=0.0)
        self._create_slider_spinbox(outer_box, "Ki (Vận tốc):", self.var_out_ki, 0.0, 0.05, 0.001, 1)

        btn_row_out = ttk.Frame(outer_box)
        btn_row_out.grid(row=2, column=0, columnspan=3, pady=6, sticky="ew")

        btn_send_out = tk.Button(btn_row_out, text="📤 ÁP DỤNG VÒNG NGOÀI", bg="#2980b9", fg="white",
                                 font=("Segoe UI", 9, "bold"), command=self.send_outer_pid)
        btn_send_out.pack(fill=tk.X, padx=4)

        # --- Khối 3: Đồng Bộ & Quản Lý Profile ---
        sync_box = ttk.LabelFrame(parent, text=" 3. Đồng Bộ & Lưu Cấu Hình Preset ", padding=8)
        sync_box.pack(fill=tk.X, pady=4)

        row_sync = ttk.Frame(sync_box)
        row_sync.pack(fill=tk.X, pady=2)

        btn_get_params = ttk.Button(row_sync, text="🔄 Đọc từ STM32 ($GET,PAR)", command=self.query_current_params)
        btn_get_params.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)

        btn_reset_i = ttk.Button(row_sync, text="🧹 Reset Tích Phân Anti-windup", command=self.reset_integrals)
        btn_reset_i.pack(side=tk.RIGHT, padx=3, expand=True, fill=tk.X)

        row_preset = ttk.Frame(sync_box)
        row_preset.pack(fill=tk.X, pady=4)

        btn_save = ttk.Button(row_preset, text="💾 Lưu Cấu Hình Ra File", command=self.save_preset)
        btn_save.pack(side=tk.LEFT, padx=3, expand=True, fill=tk.X)

        btn_load = ttk.Button(row_preset, text="📂 Tải Cấu Hình", command=self.load_preset)
        btn_load.pack(side=tk.RIGHT, padx=3, expand=True, fill=tk.X)

    def _create_slider_spinbox(self, parent, label_text, var, from_, to, step, row):
        """Tạo cụm Slider + Spinbox đồng bộ."""
        lbl = ttk.Label(parent, text=label_text, width=14)
        lbl.grid(row=row, column=0, padx=2, pady=3, sticky="w")

        slider = ttk.Scale(parent, from_=from_, to=to, variable=var, orient=tk.HORIZONTAL)
        slider.grid(row=row, column=1, padx=4, pady=3, sticky="ew")

        spin = ttk.Spinbox(parent, from_=from_, to=to, increment=step, textvariable=var, width=7,
                           format="%.3f" if step < 0.01 else "%.2f")
        spin.grid(row=row, column=2, padx=2, pady=3)

        parent.columnconfigure(1, weight=1)

    def _setup_motion_control_tab(self, parent):
        """Khung điều khiển di chuyển."""
        ctrl_frame = ttk.LabelFrame(parent, text=" Bảng Điều Khiển Di Chuyển ", padding=10)
        ctrl_frame.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        btn_container = ttk.Frame(ctrl_frame)
        btn_container.pack(pady=10)

        self.btn_fwd = tk.Button(btn_container, text="▲ TIẾN [W]", font=("Segoe UI", 10, "bold"),
                                 bg="#2ecc71", fg="white", width=14, height=2,
                                 command=lambda: self.send_command('F'))
        self.btn_fwd.grid(row=0, column=1, padx=4, pady=3)

        self.btn_left = tk.Button(btn_container, text="◀ TRÁI [A]", font=("Segoe UI", 10, "bold"),
                                  bg="#3498db", fg="white", width=12, height=2,
                                  command=lambda: self.send_command('L'))
        self.btn_left.grid(row=1, column=0, padx=4, pady=3)

        self.btn_stop = tk.Button(btn_container, text="■ DỪNG [SPACE]", font=("Segoe UI", 10, "bold"),
                                  bg="#e74c3c", fg="white", width=14, height=2,
                                  command=lambda: self.send_command('S'))
        self.btn_stop.grid(row=1, column=1, padx=4, pady=3)

        self.btn_right = tk.Button(btn_container, text="PHẢI [D] ▶", font=("Segoe UI", 10, "bold"),
                                   bg="#3498db", fg="white", width=12, height=2,
                                   command=lambda: self.send_command('R'))
        self.btn_right.grid(row=1, column=2, padx=4, pady=3)

        self.btn_bwd = tk.Button(btn_container, text="▼ LÙI [S]", font=("Segoe UI", 10, "bold"),
                                 bg="#e67e22", fg="white", width=14, height=2,
                                 command=lambda: self.send_command('B'))
        self.btn_bwd.grid(row=2, column=1, padx=4, pady=3)

        self.lbl_cmd_state = ttk.Label(ctrl_frame, text="Lệnh hiện tại: DỪNG (STOP)",
                                       font=("Segoe UI", 10, "bold"))
        self.lbl_cmd_state.pack(pady=5)

        ttk.Separator(ctrl_frame, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=10)

        btn_lpf = ttk.Button(ctrl_frame, text="Bật/Tắt SimpleFOC LPF Encoder [O]",
                             command=lambda: self.send_command('O'))
        btn_lpf.pack(pady=5)

    def bind_keyboard_shortcuts(self):
        """Hỗ trợ phím tắt điều khiển từ bàn phím."""
        for k in ("<w>", "<W>", "<Up>"):
            self.root.bind(k, lambda e: self.send_command('F'))
        for k in ("<s>", "<S>", "<Down>"):
            self.root.bind(k, lambda e: self.send_command('B'))
        for k in ("<a>", "<A>", "<Left>"):
            self.root.bind(k, lambda e: self.send_command('L'))
        for k in ("<d>", "<D>", "<Right>"):
            self.root.bind(k, lambda e: self.send_command('R'))
        self.root.bind("<space>", lambda e: self.send_command('S'))
        for k in ("<o>", "<O>"):
            self.root.bind(k, lambda e: self.send_command('O'))

    # =========================================================================
    # TCP SERVER VÀ TRUYỀN NHẬN DỮ LIỆU
    # =========================================================================

    def start_server(self):
        """Chạy TCP Socket Server trong luồng riêng."""
        self.server_running = True
        thread = threading.Thread(target=self._server_listen_loop, daemon=True)
        thread.start()

    def _server_listen_loop(self):
        try:
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_socket.bind(("0.0.0.0", self.listen_port))
            self.server_socket.listen(1)

            while self.server_running:
                try:
                    client_sock, client_addr = self.server_socket.accept()
                except OSError:
                    break
                self.client_socket = client_sock
                self.client_connected = True

                self.root.after(0, self._update_conn_ui, True, client_addr[0])

                # Luồng nhận data từ ESP32
                buffer = ""
                while self.client_connected and self.server_running:
                    try:
                        data = self.client_socket.recv(1024)
                        if not data:
                            break
                        buffer += data.decode("utf-8", errors="ignore")
                        while "\n" in buffer:
                            line, buffer = buffer.split("\n", 1)
                            line = line.strip("\r")
                            if line:
                                self.root.after(0, self.handle_incoming_line, line)
                    except Exception:
                        break

                # Mất kết nối
                self.client_connected = False
                if self.client_socket:
                    try:
                        self.client_socket.close()
                    except Exception:
                        pass
                    self.client_socket = None
                self.root.after(0, self._update_conn_ui, False, None)

        except Exception as e:
            print("Lỗi TCP Server:", e)

    def _update_conn_ui(self, connected, client_ip):
        if connected:
            self.lbl_status.config(text=f"Trạng thái: ESP32 ĐÃ KẾT NỐI ({client_ip})", foreground="#00aa00")
            self.append_monitor(f"--- [HỆ THỐNG] ESP32 ({client_ip}) đã kết nối thành công ---\n")
            # Tự động đọc thông số từ robot ngay sau khi kết nối
            self.root.after(500, self.query_current_params)
        else:
            self.lbl_status.config(text="Trạng thái: Mất kết nối, đang chờ ESP32...", foreground="#ff0000")
            self.append_monitor("--- [HỆ THỐNG] Mất kết nối với ESP32 ---\n")

    def send_raw_string(self, text):
        """Gửi chuỗi dữ liệu (kết thúc bằng \\n) xuống ESP32 -> STM32."""
        if not text.endswith("\n"):
            text += "\n"
        if self.client_connected and self.client_socket:
            try:
                self.client_socket.sendall(text.encode("ascii"))
                self.append_monitor(f"--> [GỬI]: {text.strip()}\n")
                return True
            except Exception as e:
                self.append_monitor(f"--> [LỖI GỬI]: {e}\n")
                return False
        else:
            self.append_monitor(f"--> [CẢNH BÁO]: Chưa kết nối ESP32, không thể gửi '{text.strip()}'\n")
            return False

    def send_command(self, cmd_char):
        """Gửi lệnh di chuyển 1 byte."""
        cmd_names = {'F': 'TIẾN (FORWARD)', 'B': 'LÙI (BACKWARD)', 'S': 'DỪNG (STOP)',
                     'L': 'RẼ TRÁI (LEFT)', 'R': 'RẼ PHẢI (RIGHT)', 'O': 'TOGGLE LPF'}
        self.current_cmd = cmd_names.get(cmd_char, cmd_char)
        self.lbl_cmd_state.config(text=f"Lệnh hiện tại: {self.current_cmd}")
        self.send_raw_string(cmd_char)

    # =========================================================================
    # LỆNH CẤU HÌNH TUNE PID
    # =========================================================================

    def send_inner_pid(self):
        """Gửi bộ thông số PID vòng trong + Zero Offset."""
        kp = self.var_in_kp.get()
        ki = self.var_in_ki.get()
        kd = self.var_in_kd.get()
        offset = self.var_zero_offset.get()

        cmd_in = f"$SET,IN,{kp:.3f},{ki:.3f},{kd:.3f}\n"
        cmd_zero = f"$SET,ZERO,{offset:.3f}\n"
        self.send_raw_string(cmd_in)
        self.root.after(30, lambda: self.send_raw_string(cmd_zero))

    def send_outer_pid(self):
        """Gửi bộ thông số PI vòng ngoài."""
        kp = self.var_out_kp.get()
        ki = self.var_out_ki.get()
        cmd_out = f"$SET,OUT,{kp:.4f},{ki:.4f}\n"
        self.send_raw_string(cmd_out)

    def calibrate_zero_point(self):
        """Lấy góc nghiêng hiện tại làm Điểm cân bằng cơ khí (Zero Point)."""
        current_p = self.latest_pitch
        # Cập nhật vào Slider/Spinbox và gửi xuống STM32
        self.var_zero_offset.set(round(current_p, 3))
        cmd_zero = f"$SET,ZERO,{current_p:.3f}\n"
        self.send_raw_string(cmd_zero)
        self.append_monitor(f"--- [ZERO CALIB] Đã đặt Mechanical Zero Offset = {current_p:.3f}° ---\n")

    def query_current_params(self):
        """Gửi truy vấn toàn bộ thông số đang chạy trên STM32."""
        self.send_raw_string("$GET,PAR\n")

    def reset_integrals(self):
        """Xóa tích phân chống bão hòa anti-windup."""
        self.send_raw_string("$CMD,RESET_I\n")

    def save_preset(self):
        """Lưu toàn bộ thông số ra file JSON."""
        preset = {
            "inner_kp": round(self.var_in_kp.get(), 3),
            "inner_ki": round(self.var_in_ki.get(), 3),
            "inner_kd": round(self.var_in_kd.get(), 3),
            "zero_offset": round(self.var_zero_offset.get(), 3),
            "outer_kp": round(self.var_out_kp.get(), 4),
            "outer_ki": round(self.var_out_ki.get(), 4)
        }
        try:
            with open(PRESET_FILE, "w", encoding="utf-8") as f:
                json.dump(preset, f, indent=4)
            messagebox.showinfo("Lưu Cấu Hình", f"Đã lưu thông số PID vào file {PRESET_FILE} thành công!")
        except Exception as e:
            messagebox.showerror("Lỗi Lưu", f"Không thể lưu file preset:\n{e}")

    def load_preset(self):
        """Đọc thông số từ file JSON và điền lên giao diện."""
        if not os.path.exists(PRESET_FILE):
            messagebox.showwarning("Chưa có file", f"Không tìm thấy file {PRESET_FILE}!")
            return
        try:
            with open(PRESET_FILE, "r", encoding="utf-8") as f:
                p = json.load(f)
            self.var_in_kp.set(p.get("inner_kp", 6.5))
            self.var_in_ki.set(p.get("inner_ki", 0.0))
            self.var_in_kd.set(p.get("inner_kd", 0.20))
            self.var_zero_offset.set(p.get("zero_offset", 0.0))
            self.var_out_kp.set(p.get("outer_kp", 0.0))
            self.var_out_ki.set(p.get("outer_ki", 0.0))
            self.append_monitor(f"--- [PRESET] Đã nạp thông số từ {PRESET_FILE} lên giao diện (Nhấn Áp dụng để gửi STM32) ---\n")
        except Exception as e:
            messagebox.showerror("Lỗi Tải", f"Không thể đọc file preset:\n{e}")

    # =========================================================================
    # XỬ LÝ DỮ LIỆU NHẬN ĐƯỢC (TELEMETRY & ACK & PAR)
    # =========================================================================

    def handle_incoming_line(self, line):
        """Phân tích các gói Telemetry $PID, $ACK, $PAR từ STM32."""
        # 1. Gói phản hồi xác nhận $ACK
        if line.startswith("$ACK,"):
            self.append_monitor(f"<-- [XÁC NHẬN TỪ STM32]: {line}\n")
            return

        # 2. Gói thông số hiện tại $PAR,kp_in,ki_in,kd_in,kp_out,ki_out,zero_offset
        if line.startswith("$PAR,"):
            parts = line.split(",")
            if len(parts) >= 7:
                try:
                    self.var_in_kp.set(float(parts[1]))
                    self.var_in_ki.set(float(parts[2]))
                    self.var_in_kd.set(float(parts[3]))
                    self.var_out_kp.set(float(parts[4]))
                    self.var_out_ki.set(float(parts[5]))
                    self.var_zero_offset.set(float(parts[6]))
                    self.append_monitor(f"<-- [ĐÃ ĐỒNG BỘ THÔNG SỐ TỪ STM32]: {line}\n")
                except ValueError:
                    pass
            return

        # 3. Gói dữ liệu định kỳ $PID
        # Định dạng: $PID,Time_ms,Pitch,Target,Safe,GyroRate,PWM_L,PWM_R,RPM_L,RPM_R,Cmd
        if line.startswith("$PID,"):
            parts = line.split(",")
            if len(parts) >= 11:
                try:
                    # time_ms = int(parts[1])
                    pitch = float(parts[2])
                    target = float(parts[3])
                    safe = int(parts[4])
                    gyro = float(parts[5])
                    pwm_l = int(parts[6])
                    pwm_r = int(parts[7])
                    rpm_l = float(parts[8])
                    rpm_r = float(parts[9])
                    # cmd = parts[10]

                    self.latest_pitch = pitch
                    self.latest_target = target
                    self.latest_gyro = gyro
                    self.latest_pwm_l = pwm_l
                    self.latest_pwm_r = pwm_r
                    self.latest_speed_l = rpm_l
                    self.latest_speed_r = rpm_r
                    self.is_robot_safe = (safe == 1)

                    # Đưa vào Scope Canvas
                    pwm_ratio = (abs(pwm_l) + abs(pwm_r)) / 2000.0  # Chuẩn hóa về [0, 1]
                    self.scope.append_sample(pitch, target, pwm_ratio)

                    # Ghi file log CSV nếu đang bật
                    if self.is_logging and self.csv_writer:
                        self.sample_count += 1
                        now_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
                        row = [now_str, line] + parts[1:]
                        self.csv_writer.writerow(row)
                        if self.sample_count % 10 == 0:
                            self.log_file.flush()
                        self.lbl_log_status.config(
                            text=f"Đang ghi: {os.path.basename(self.log_filename)} ({self.sample_count} mẫu)",
                            foreground="#008800"
                        )
                except Exception:
                    pass
        else:
            # Thông tin hệ thống / text thông thường từ STM32
            self.append_monitor(line + "\n")

    def _ui_update_loop(self):
        """Vòng lặp cập nhật giao diện và vẽ lại Scope định kỳ 30 FPS."""
        # Cập nhật thanh hiển thị tức thời
        pitch_color = "#f1c40f" if abs(self.latest_pitch) < 15.0 else "#e74c3c"
        self.lbl_val_pitch.config(text=f"Pitch: {self.latest_pitch:+.2f}°", foreground=pitch_color)
        self.lbl_val_gyro.config(text=f"Gyro: {self.latest_gyro:+.1f} dps")
        self.lbl_val_speed.config(text=f"RPM: {self.latest_speed_l:.1f} | {self.latest_speed_r:.1f}")
        self.lbl_val_pwm.config(text=f"PWM: {self.latest_pwm_l:+d} | {self.latest_pwm_r:+d}")

        if self.is_robot_safe:
            self.lbl_val_state.config(text="CÂN BẰNG (SAFE)", foreground="#2ecc71")
        else:
            self.lbl_val_state.config(text="NGÃ (FALLEN - CUT OFF)", foreground="#e74c3c")

        # Vẽ lại đồ thị
        self.scope.redraw()

        # Tiếp tục vòng lặp 33ms ≈ 30 FPS
        self.root.after(33, self._ui_update_loop)

    # =========================================================================
    # QUẢN LÝ GHI LOG CSV
    # =========================================================================

    def toggle_logging(self):
        """Bật / Tắt ghi file CSV phục vụ phân tích Tune PID."""
        if not self.is_logging:
            os.makedirs("logs", exist_ok=True)
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.log_filename = os.path.join("logs", f"pid_tune_{timestamp}.csv")
            try:
                self.log_file = open(self.log_filename, mode="w", newline="", encoding="utf-8")
                self.csv_writer = csv.writer(self.log_file)
                self.csv_writer.writerow([
                    "System_Time", "Raw_Data", "Time_ms", "Pitch_deg", "Target_deg",
                    "Safe_Flag", "GyroRate_dps", "PWM_L", "PWM_R", "RPM_L", "RPM_R", "Command"
                ])
                self.is_logging = True
                self.sample_count = 0
                self.btn_log.config(text="■ DỪNG GHI CSV", bg="#e74c3c")
                self.lbl_log_status.config(text=f"Bắt đầu ghi: {os.path.basename(self.log_filename)}", foreground="#008800")
                self.append_monitor(f"--- [LOGGING BẬT] File: {self.log_filename} ---\n")
            except Exception as e:
                messagebox.showerror("Lỗi mở file", f"Không thể tạo file log:\n{e}")
        else:
            self.is_logging = False
            if self.log_file:
                try:
                    self.log_file.flush()
                    self.log_file.close()
                except Exception:
                    pass
                self.log_file = None
                self.csv_writer = None
            self.btn_log.config(text="● BẮT ĐẦU GHI CSV", bg="#3498db")
            self.lbl_log_status.config(text=f"Đã lưu {self.sample_count} mẫu vào {os.path.basename(self.log_filename)}",
                                       foreground="#000000")
            self.append_monitor(f"--- [LOGGING ĐÃ DỪNG] Tổng số mẫu: {self.sample_count} ---\n")

    def open_logs_folder(self):
        """Mở thư mục logs trong Explorer."""
        log_dir = os.path.abspath("logs")
        os.makedirs(log_dir, exist_ok=True)
        os.system(f'explorer "{log_dir}"')

    def append_monitor(self, text):
        self.txt_monitor.insert(tk.END, text)
        if self.var_autoscroll.get():
            self.txt_monitor.see(tk.END)

    def clear_monitor(self):
        self.txt_monitor.delete("1.0", tk.END)

    def on_closing(self):
        self.server_running = False
        if self.is_logging:
            self.toggle_logging()
        if self.client_socket:
            try:
                self.client_socket.close()
            except Exception:
                pass
        if self.server_socket:
            try:
                self.server_socket.close()
            except Exception:
                pass
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    # Cài đặt style ttk
    style = ttk.Style(root)
    if "clam" in style.theme_names():
        style.theme_use("clam")
    app = XeCanBangDashboard(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()
