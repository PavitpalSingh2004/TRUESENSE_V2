import threading
import queue
import socket
import time
import os
import sys
from datetime import datetime
import numpy as np
import pandas as pd
try:
    import ftd2xx as ftdi
except ImportError:
    ftdi = None
from PyQt6 import QtGui
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QVBoxLayout, QHBoxLayout, QWidget,
    QPushButton, QComboBox, QLabel, QLineEdit, QDialog,
    QFormLayout, QDialogButtonBox, QCheckBox, QGroupBox, QSpinBox,
    QPlainTextEdit
)
from PyQt6.QtCore import QTimer, QEvent, QEventLoop
import pyqtgraph as pg

from hardware.interfaces import UDPStreamer, FTDIStreamer, ESP32Interface


class SettingsDialog(QDialog):
    def __init__(self, current_fps=60, parent=None):
        super().__init__(parent)
        self.setWindowTitle("GUI Display Settings")
        self.setFixedSize(280, 130)

        layout = QVBoxLayout(self)
        form_layout = QFormLayout()

        self.fps_combo = QComboBox()
        self.fps_options = [30, 60, 120, 144, 165, 240]
        for fps in self.fps_options:
            self.fps_combo.addItem(f"{fps} Hz / FPS", fps)

        if current_fps in self.fps_options:
            self.fps_combo.setCurrentIndex(self.fps_options.index(current_fps))

        form_layout.addRow("Display Refresh Rate:", self.fps_combo)
        layout.addLayout(form_layout)

        button_box = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel
        )
        button_box.accepted.connect(self.accept)
        button_box.rejected.connect(self.reject)
        layout.addWidget(button_box)

    def get_selected_fps(self):
        return self.fps_combo.currentData()


class ConfigurationDialog(QDialog):
    CONST_0 = 700  # us (Maximum Frame sampling rate=1/CONST_0)
    CONST_1 = 470  # (µs) Overhead time added to IntegTime for max rate check (IntegTime + CONST_1 < 1/SamplingRate)
    CONST_2 = 62.1  # (µs) Minimum allowed hardware Integration Time threshold (IntegTime > CONST_2)

    # ─── ESP Parameter Calculation Constants ───
    CONST_4 = 1.4  # (µs) Integration Time step quantization quantum (Steps = IntegTime / CONST_4)
    CONST_5 = 48   # Base integer offset for ESP DELAY count (delay = steps - CONST_5)

    def __init__(self, current_integ=100.0, current_rate=1000.0, is_streaming=False, 
                 current_leds="000", on_apply_callback=None, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Hardware Configuration")
        self.setFixedSize(560, 310)
        self.is_streaming_active = is_streaming
        self.on_apply_callback = on_apply_callback

        main_layout = QVBoxLayout(self)
        columns_layout = QHBoxLayout()

        left_box = QGroupBox("Timing & Sampling")
        form_layout = QFormLayout(left_box)

        self.txt_integ = QLineEdit(f"{current_integ:.2f}")
        self.txt_rate = QLineEdit(f"{current_rate:.2f}")

        form_layout.addRow("Integration Time (µs):", self.txt_integ)
        form_layout.addRow("Sampling Rate (Hz):", self.txt_rate)

        self.lbl_esp_params = QLabel("ESP Variables: --")
        self.lbl_esp_params.setStyleSheet("color: #0066cc; font-size: 11px;")
        form_layout.addRow(self.lbl_esp_params)

        columns_layout.addWidget(left_box, stretch=1)

        right_box = QGroupBox("LED Controls")
        led_layout = QVBoxLayout(right_box)

        self.chk_uva = QCheckBox("UVA LED (365nm)")
        self.chk_white = QCheckBox("White LED")
        self.chk_nir = QCheckBox("NIR LED (850nm)")

        if len(current_leds) == 3:
            self.chk_uva.setChecked(current_leds[0] == '1')
            self.chk_white.setChecked(current_leds[1] == '1')
            self.chk_nir.setChecked(current_leds[2] == '1')

        led_layout.addWidget(self.chk_uva)
        led_layout.addWidget(self.chk_white)
        led_layout.addWidget(self.chk_nir)
        led_layout.addStretch()

        columns_layout.addWidget(right_box, stretch=1)
        main_layout.addLayout(columns_layout)

        self.lbl_info = QLabel("")
        self.lbl_info.setWordWrap(True)
        main_layout.addWidget(self.lbl_info)

        self.button_box = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | 
            QDialogButtonBox.StandardButton.Apply | 
            QDialogButtonBox.StandardButton.Cancel
        )

        self.btn_ok = self.button_box.button(QDialogButtonBox.StandardButton.Ok)
        self.btn_apply = self.button_box.button(QDialogButtonBox.StandardButton.Apply)

        self.btn_apply.clicked.connect(self.handle_apply)
        self.btn_ok.clicked.connect(self.handle_ok)
        self.button_box.rejected.connect(self.reject)
        main_layout.addWidget(self.button_box)

        self.txt_integ.installEventFilter(self)
        self.txt_rate.installEventFilter(self)

        self.txt_integ.textChanged.connect(self.validate_inputs)
        self.txt_rate.textChanged.connect(self.validate_inputs)

        self.validate_inputs()

    def eventFilter(self, watched, event):
        if event.type() == QEvent.Type.FocusIn:
            QTimer.singleShot(10, self.validate_inputs)
        return super().eventFilter(watched, event)

    def compute_esp_variables(self, t_integ, f_rate):
        steps = int(round(t_integ / self.CONST_4))
        quantized_integ = round(steps * self.CONST_4, 2)  # <--- Rounded to 2 decimals
        delay = max(1, steps - self.CONST_5)
        interval = int(round(1_000_000.0 / f_rate))
        return quantized_integ, delay, interval

    def get_led_mask(self):
        uva = "1" if self.chk_uva.isChecked() else "0"
        white = "1" if self.chk_white.isChecked() else "0"
        nir = "1" if self.chk_nir.isChecked() else "0"
        return f"{uva}{white}{nir}"

    def update_esp_preview(self, t_integ, f_rate):
        q_integ, delay, interval = self.compute_esp_variables(t_integ, f_rate)
        self.lbl_esp_params.setText(
            f"Effective Integral: {q_integ:.2f}µs\n"
            f"DELAY: {delay} | INTERVAL: {interval}µs"
        )

    def validate_inputs(self):
        integ_str = self.txt_integ.text().strip()
        rate_str = self.txt_rate.text().strip()

        integ_focused = self.txt_integ.hasFocus()
        rate_focused = self.txt_rate.hasFocus()

        try:
            t_integ = float(integ_str) if integ_str else None
            f_rate = float(rate_str) if rate_str else None
        except ValueError:
            self.set_validation_state(valid=False, message="Error: Please enter valid numeric values!", is_error=True)
            self.lbl_esp_params.setText("ESP Variables: Invalid input")
            return

        if t_integ is None or f_rate is None:
            self.set_validation_state(valid=False, message="Error: Input fields cannot be empty!", is_error=True)
            self.lbl_esp_params.setText("ESP Variables: Waiting for input...")
            return

        if t_integ < self.CONST_2:
            error_msg = f"Error: Integration time must be >= {self.CONST_2} µs!"
            self.set_validation_state(valid=False, message=error_msg, is_error=True)
            self.lbl_esp_params.setText("ESP Variables: Integration Time too low")
            return

        if f_rate <= 0:
            error_msg = "Error: Sampling rate must be > 0 Hz!"
            self.set_validation_state(valid=False, message=error_msg, is_error=True)
            self.lbl_esp_params.setText("ESP Variables: Sampling rate non-positive")
            return

        max_period = 1_000_000.0 / f_rate
        max_integ = max_period - self.CONST_1
        max_rate = 1_000_000.0 / (t_integ + self.CONST_1)

        if (t_integ + self.CONST_1) >= max_period:
            if integ_focused:
                error_msg = f"Integration time invalid! For {f_rate:.1f} Hz rate, Integration Time must be < {max_integ:.2f} µs."
            elif rate_focused:
                error_msg = f"Sampling rate invalid! For {t_integ:.2f} µs integration, Sampling Rate must be < {max_rate:.1f} Hz."
            else:
                error_msg = f"Error: Integration Time + {self.CONST_1}µs must be < 1/Sampling Rate!"

            self.set_validation_state(valid=False, message=error_msg, is_error=True)
            self.lbl_esp_params.setText("ESP Variables: Constraint violated")
            return

        if integ_focused:
            range_info = f"Range Info: For {f_rate:.1f} Hz rate, valid Integration Time is between {self.CONST_2 :.2f} µs and {max_integ:.2f} µs."
        elif rate_focused:
            range_info = f"Range Info: For {t_integ:.2f} µs integration, valid Sampling Rate is up to {max_rate:.1f} Hz."
        else:
            range_info = "Configuration valid."

        self.update_esp_preview(t_integ, f_rate)
        self.set_validation_state(valid=True, message=range_info, is_error=False)

    def set_validation_state(self, valid, message, is_error=False):
        if self.is_streaming_active:
            self.btn_ok.setEnabled(False)
            self.btn_apply.setEnabled(False)
            self.lbl_info.setStyleSheet("color: #dc2626; font-weight: bold;")
            self.lbl_info.setText("Error: Stop streaming before applying configuration!")
            return

        self.btn_ok.setEnabled(valid)
        self.btn_apply.setEnabled(valid)

        if is_error:
            self.lbl_info.setStyleSheet("color: #dc2626; font-weight: bold;")
        elif "Range Info:" in message:
            self.lbl_info.setStyleSheet("color: #d97706; font-weight: bold;")
        else:
            self.lbl_info.setStyleSheet("color: #16a34a; font-weight: bold;")

        self.lbl_info.setText(message)

    def handle_apply(self):
        t_integ = float(self.txt_integ.text().strip())
        f_rate = float(self.txt_rate.text().strip())
        if self.on_apply_callback:
            q_integ, delay, interval = self.compute_esp_variables(t_integ, f_rate)
            led_mask = self.get_led_mask()
            
            self.lbl_info.setStyleSheet("color: #d97706; font-weight: bold;")
            self.lbl_info.setText("Verifying feedback from ESP32...")
            QApplication.processEvents()

            success, msg = self.on_apply_callback(q_integ, f_rate, delay, interval, led_mask)
            
            if success:
                self.lbl_info.setStyleSheet("color: #16a34a; font-weight: bold;")
                self.lbl_info.setText("Configuration applied successfully!")
                return True
            else:
                self.lbl_info.setStyleSheet("color: #dc2626; font-weight: bold;")
                self.lbl_info.setText(f"Setting not applied! ({msg})")
                self.btn_apply.setEnabled(True)
                self.btn_ok.setEnabled(True)
                return False
        return False

    def handle_ok(self):
        if self.handle_apply():
            self.accept()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("High-Speed Reflectometer GUI")
        self.resize(1150, 650)

        self.streamer = None
        self.pixels = 288
        # ─── Load Pixel-to-Wavelength Calibration ───
        self.x_axis = self.load_pixel_mapping("pixel_mapping.csv")
        
        self.target_fps = 60
        self.total_received_frames = 0

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        control_layout = QHBoxLayout()

        self.mode_selector = QComboBox()
        self.mode_selector.addItems(["Wi-Fi (UDP)", "Wired (FTDI)"])
        self.mode_selector.setCurrentText("Wired (FTDI)")
        control_layout.addWidget(QLabel("Connection:"))
        control_layout.addWidget(self.mode_selector)

        self.btn_start = QPushButton("Start Stream")
        self.btn_start.clicked.connect(self.start_acquisition)
        control_layout.addWidget(self.btn_start)

        self.btn_single = QPushButton("Single Capture")
        self.btn_single.clicked.connect(self.single_acquisition)
        control_layout.addWidget(self.btn_single)

        self.btn_stop = QPushButton("Stop Stream")
        self.btn_stop.clicked.connect(self.stop_acquisition)
        self.btn_stop.setEnabled(False)
        control_layout.addWidget(self.btn_stop)

        self.btn_log = QPushButton("Start Logging")
        self.btn_log.setCheckable(True)
        self.btn_log.clicked.connect(self.toggle_logging)
        control_layout.addWidget(self.btn_log)

        self.lbl_status = QLabel("Status: Idle")
        self.lbl_status.setStyleSheet("font-weight: bold; color: #555;")
        control_layout.addWidget(self.lbl_status)

        control_layout.addStretch()

        self.btn_config = QPushButton("🛠 Configure")
        self.btn_config.setFixedSize(125, 32)
        self.btn_config.setStyleSheet("font-size: 15px; font-weight: bold;")
        self.btn_config.setToolTip("Hardware Configuration")
        self.btn_config.clicked.connect(self.open_config_dialog)
        control_layout.addWidget(self.btn_config)

        self.btn_settings = QPushButton("⚙")
        self.btn_settings.setFixedSize(32, 32)
        self.btn_settings.setStyleSheet("font-size: 16px; font-weight: bold;")
        self.btn_settings.setToolTip("Display Settings")
        self.btn_settings.clicked.connect(self.open_settings_dialog)
        control_layout.addWidget(self.btn_settings)

        main_layout.addLayout(control_layout)

        content_layout = QHBoxLayout()
        left_column_layout = QVBoxLayout()

# ─── Plot Widget Setup ───
        self.plot_widget = pg.PlotWidget(title="Live Spectrum")
        self.plot_widget.setLabel('left', 'ADC Counts (16-bit)')
        self.plot_widget.setLabel('bottom', 'Wavelength (nm)')
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)

        # Fix Y-Axis limits
        self.plot_widget.setYRange(0, 65535)

        # Fix X-Axis limits (adjust to match your min and max wavelength)
        self.plot_widget.setXRange(self.x_axis[0], self.x_axis[-1])

        # Disable dragging, panning, and mouse zoom
        self.plot_widget.setMouseEnabled(x=False, y=False)
        self.plot_widget.setMenuEnabled(False)  # Disables right-click context menu

        self.curve = self.plot_widget.plot(pen=pg.mkPen('#00aaff', width=2))
        left_column_layout.addWidget(self.plot_widget, stretch=14)

        metrics_box = QGroupBox("Live Connection Telemetry & Plotter Control")
        metrics_layout = QHBoxLayout(metrics_box)
        metrics_layout.setContentsMargins(10, 2, 10, 2)

        self.lbl_mbps = QLabel("Data Rate: 0.00 Mbps")
        self.lbl_mbps.setStyleSheet("font-weight: bold; color: #0066cc;")
        metrics_layout.addWidget(self.lbl_mbps)

        metrics_layout.addSpacing(15)

        self.lbl_hw_fps = QLabel("Hardware FPS: 0.0 Hz")
        self.lbl_hw_fps.setStyleSheet("font-weight: bold; color: #0f766e;")
        metrics_layout.addWidget(self.lbl_hw_fps)

        metrics_layout.addSpacing(15)

        metrics_layout.addWidget(QLabel("Plot FPS:"))
        self.spin_plot_fps = QSpinBox()
        self.spin_plot_fps.setRange(1, self.target_fps)
        self.spin_plot_fps.setValue(self.target_fps)
        self.spin_plot_fps.setSuffix(" FPS")
        self.spin_plot_fps.valueChanged.connect(self.update_nth_frame_subsampling)
        metrics_layout.addWidget(self.spin_plot_fps)

        self.lbl_nth_info = QLabel("(Showing every 1st frame)")
        self.lbl_nth_info.setStyleSheet("color: #666;")
        metrics_layout.addWidget(self.lbl_nth_info)

        metrics_layout.addStretch()

        left_column_layout.addWidget(metrics_box, stretch=1)
        content_layout.addLayout(left_column_layout, stretch=72)

        right_box = QGroupBox("ESP32 Messages (UART / UDP)")
        right_layout = QVBoxLayout(right_box)
        right_layout.setContentsMargins(6, 6, 6, 6)

        self.txt_esp_log = QPlainTextEdit()
        self.txt_esp_log.setReadOnly(True)
        self.txt_esp_log.setMaximumBlockCount(500)
        self.txt_esp_log.setStyleSheet(
            "QPlainTextEdit {"
            "   background-color: #121212;"
            "   color: #00ff66;"
            "   font-family: Consolas, Monospace, 'Courier New';"
            "   font-size: 11px;"
            "   border: 1px solid #333;"
            "   border-radius: 4px;"
            "}"
        )
        self.txt_esp_log.setPlaceholderText("ESP status & command messages will appear here...")

        right_layout.addWidget(self.txt_esp_log)
        content_layout.addWidget(right_box, stretch=28)

        main_layout.addLayout(content_layout)

        self.gui_refresh_rate = max(1, int(1000 / self.target_fps))
        self.update_timer = QTimer()
        self.update_timer.timeout.connect(self.update_plot)

        self.msg_timer = QTimer()
        self.msg_timer.timeout.connect(self.poll_esp_messages)
        self.msg_timer.start(100)

        self.integration_time = 100.0  # µs
        self.sampling_rate = 1000.0     # Hz
        self.current_leds = "000"       # Default LEDs OFF

        self.mode_selector.currentTextChanged.connect(self.on_mode_changed)

        # Change bottom label from "Pixel Index" to "Wavelength (nm)"
        self.plot_widget = pg.PlotWidget(title="Live Spectrum")
        self.plot_widget.setLabel("left", "ADC Counts (16-bit)")
        self.plot_widget.setLabel("bottom", "Wavelength (nm)")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.setYRange(0, 65535)


    def on_mode_changed(self, new_mode):
        if self.streamer:
            self.streamer.stop_stream()
            self.streamer = None

        self.lbl_status.setText(f"Status: Switched to {new_mode}")
        self.lbl_status.setStyleSheet("font-weight: bold; color: #555;")
        
    def _ensure_streamer(self):
        target_class = UDPStreamer if self.mode_selector.currentText() == "Wi-Fi (UDP)" else FTDIStreamer
        
        if self.streamer is None or not isinstance(self.streamer, target_class):
            if self.streamer:
                self.streamer.stop_stream()
            self.streamer = target_class(pixels=self.pixels)
            self.streamer.start_stream()

    def poll_esp_messages(self):
        if self.streamer is None:
            return

        while not self.streamer.msg_queue.empty():
            try:
                msg = self.streamer.msg_queue.get_nowait()
                self.txt_esp_log.appendPlainText(msg)
                
                # Move cursor to the end and scroll down
                self.txt_esp_log.moveCursor(QtGui.QTextCursor.MoveOperation.End)
                self.txt_esp_log.ensureCursorVisible()
            except Exception:
                break

    def send_command_with_ack(self, cmd_string, expected_acks, timeout_ms=1200):
        self._ensure_streamer()
        if not self.streamer:
            return False, "Streamer interface connection failed"

        self.poll_esp_messages()
        received_res = [None]

        def check_queue():
            while not self.streamer.msg_queue.empty():
                try:
                    msg = self.streamer.msg_queue.get_nowait()
                    self.txt_esp_log.appendPlainText(msg)
                    self.txt_esp_log.moveCursor(QtGui.QTextCursor.MoveOperation.End)
                    self.txt_esp_log.ensureCursorVisible()

                    if "ERROR:" in msg:
                        err_detail = msg.split("ERROR:", 1)[1].strip() if "ERROR:" in msg else msg
                        received_res[0] = (False, f"ESP Error ({err_detail})")
                        loop.quit()
                        return

                    for ack in expected_acks:
                        if ack in msg:
                            received_res[0] = (True, ack)
                            loop.quit()
                            return
                except Exception:
                    break

        loop = QEventLoop()

        timer = QTimer()
        timer.setSingleShot(True)
        timer.timeout.connect(loop.quit)

        poll_timer = QTimer()
        poll_timer.timeout.connect(check_queue)
        self.msg_timer.stop()
        self.streamer.send_command(cmd_string)

        poll_timer.start(20)
        timer.start(timeout_ms)

        loop.exec()

        poll_timer.stop()
        timer.stop()
        self.msg_timer.start(100) 
        check_queue()

        if received_res[0] is not None:
            return received_res[0]
        else:
            return False, "Feedback not received from ESP32 (Timeout)"

    def start_acquisition(self):
        self._ensure_streamer()
        self.lbl_status.setText("Status: Starting Stream...")
        self.lbl_status.setStyleSheet("font-weight: bold; color: #d97706;")
        QApplication.processEvents()

        success, resp = self.send_command_with_ack("START", ["STATUS: STARTED", "STATUS: ALREADY_RUNNING"], timeout_ms=1500)

        if success:
            self.streamer.reset_telemetry()
            self.total_received_frames = 0

            self.btn_start.setEnabled(False)
            self.btn_single.setEnabled(False)
            self.btn_stop.setEnabled(True)
            self.mode_selector.setEnabled(False)

            self.lbl_status.setText("Status: Streaming Active")
            self.lbl_status.setStyleSheet("font-weight: bold; color: green;")
            self.update_timer.start(self.gui_refresh_rate)
        else:
            self.lbl_status.setText(f"Start Failed: {resp}")
            self.lbl_status.setStyleSheet("font-weight: bold; color: #dc2626;")
            
            self.btn_start.setEnabled(True)
            self.btn_single.setEnabled(True)
            self.btn_stop.setEnabled(False)
            self.mode_selector.setEnabled(True)

    def single_acquisition(self):
        self._ensure_streamer()
        self.lbl_status.setText("Status: Requesting Single Capture...")
        self.lbl_status.setStyleSheet("font-weight: bold; color: #d97706;")

        self.lbl_mbps.setText("Data Rate: N/A (Single)")
        self.lbl_hw_fps.setText("Hardware FPS: N/A (Single)")
        QApplication.processEvents()

        success, resp = self.send_command_with_ack("SINGLE", ["STATUS: SINGLE_DONE"], timeout_ms=1500)

        if success:
            QTimer.singleShot(100, self._process_single_frame)
        else:
            self.lbl_status.setText(f"Single Capture Failed: {resp}")
            self.lbl_status.setStyleSheet("font-weight: bold; color: #dc2626;")

    def _process_single_frame(self):
        if not self.streamer:
            return

        latest_data = None
        while not self.streamer.data_queue.empty():
            try:
                latest_data = self.streamer.data_queue.get_nowait()
            except Exception:
                pass

        if latest_data is not None and len(latest_data) == len(self.x_axis):
            self.curve.setData(self.x_axis, latest_data)
            self.lbl_status.setText("Status: Single Capture Rendered")
            self.lbl_status.setStyleSheet("font-weight: bold; color: green;")

    def stop_acquisition(self):
        if self.streamer:
            self.lbl_status.setText("Status: Stopping Stream...")
            self.lbl_status.setStyleSheet("font-weight: bold; color: #d97706;")
            QApplication.processEvents()

            success, resp = self.send_command_with_ack("STOP", ["STATUS: STOPPED", "STATUS: ALREADY_STOPPED"], timeout_ms=1200)

            if not success:
                self.txt_esp_log.appendPlainText(f"[GUI Warning] Stop ACK missing ({resp}). Cleaning up local connection.")
                self.txt_esp_log.moveCursor(QtGui.QTextCursor.MoveOperation.End)
                self.txt_esp_log.ensureCursorVisible()
            self.streamer.reset_telemetry()
            if not self.streamer.is_logging:
                self.streamer.stop_stream()
                self.streamer = None

        self.update_timer.stop()

        self.lbl_mbps.setText("Data Rate: 0.00 Mbps")
        self.lbl_hw_fps.setText("Hardware FPS: 0.0 Hz")

        self.btn_start.setEnabled(True)
        self.btn_single.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self.mode_selector.setEnabled(True)

        self.lbl_status.setText("Status: Idle / Stopped")
        self.lbl_status.setStyleSheet("font-weight: bold; color: #555;")

    def toggle_logging(self):
        if self.btn_log.isChecked():
            self._ensure_streamer()
            self.streamer.start_logging()
            self.btn_log.setText("Stop Logging")
            self.btn_log.setStyleSheet("background-color: #ff4d4d; color: white; font-weight: bold;")
            self.lbl_status.setText("Status: Logging Active (0 frames)")
            self.lbl_status.setStyleSheet("font-weight: bold; color: red;")
        else:
            if self.streamer and self.streamer.is_logging:
                mode = self.mode_selector.currentText() if hasattr(self, 'mode_selector') else "Wired (FTDI)"
                metadata = {
                    "Connection Mode": mode,
                    "Pixel Count": self.pixels,
                    "Total Frames Recorded": self.streamer.log_frame_counter,
                    "Wavelength Min (nm)": f"{self.x_axis[0]:.2f}",
                    "Wavelength Max (nm)": f"{self.x_axis[-1]:.2f}",
                }

                saved_path = self.streamer.stop_logging(metadata=metadata, wavelengths=self.x_axis)

                if saved_path:
                    self.lbl_status.setText(f"Saved: {saved_path}")
                    self.lbl_status.setStyleSheet("font-weight: bold; color: green;")
                else:
                    self.lbl_status.setText("Status: No frames logged.")
                    self.lbl_status.setStyleSheet("font-weight: bold; color: #555;")

            self.btn_log.setText("Start Logging")
            self.btn_log.setStyleSheet("")

            # FIX: Changed setEnabled() to isEnabled()
            if self.streamer and not self.btn_stop.isEnabled():
                self.streamer.stop_stream()
                self.streamer = None
                
    def get_current_hw_fps(self):
        if self.streamer and self.streamer.current_hardware_fps > 0:
            return self.streamer.current_hardware_fps
        return getattr(self, 'sampling_rate', 1000.0)

    def update_nth_frame_subsampling(self):
        plot_fps = self.spin_plot_fps.value()
        hw_fps = self.get_current_hw_fps()
        
        nth = max(1, int(round(hw_fps / max(1, plot_fps))))
        
        if nth == 1:
            self.lbl_nth_info.setText("(Showing every 1st frame)")
        elif nth == 2:
            self.lbl_nth_info.setText("(Showing every 2nd frame)")
        elif nth == 3:
            self.lbl_nth_info.setText("(Showing every 3rd frame)")
        else:
            self.lbl_nth_info.setText(f"(Showing every {nth}th frame)")

    def update_plot(self):
        if not self.streamer:
            return

        self.lbl_mbps.setText(f"Data Rate: {self.streamer.current_mbps:.2f} Mbps")
        self.lbl_hw_fps.setText(f"Hardware FPS: {self.streamer.current_hardware_fps:.1f} Hz")

        if self.streamer.is_logging:
            self.lbl_status.setText(f"Status: Logging Active ({self.streamer.log_frame_counter} frames)")

        self.update_nth_frame_subsampling()

        plot_fps = self.spin_plot_fps.value()
        hw_fps = self.get_current_hw_fps()
        nth_step = max(1, int(round(hw_fps / max(1, plot_fps))))

        latest_data = None
        while not self.streamer.data_queue.empty():
            try:
                frame = self.streamer.data_queue.get_nowait()
                self.total_received_frames += 1
                
                if self.total_received_frames % nth_step == 0:
                    latest_data = frame
            except Exception:
                pass

        if latest_data is not None and len(latest_data) == len(self.x_axis):
            self.curve.setData(self.x_axis, latest_data)

    def closeEvent(self, event):
        if self.streamer and self.streamer.is_logging:
            self.streamer.stop_logging()
        self.stop_acquisition()
        event.accept()

    def open_settings_dialog(self):
        dialog = SettingsDialog(current_fps=self.target_fps, parent=self)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            new_fps = dialog.get_selected_fps()
            if new_fps != self.target_fps:
                self.target_fps = new_fps
                self.gui_refresh_rate = max(1, int(1000 / self.target_fps))

                self.spin_plot_fps.setRange(1, self.target_fps)
                if self.spin_plot_fps.value() > self.target_fps:
                    self.spin_plot_fps.setValue(self.target_fps)
                self.update_nth_frame_subsampling()

                print(f"[Settings] Display target updated to {self.target_fps} FPS ({self.gui_refresh_rate} ms interval)")

                if self.update_timer.isActive():
                    self.update_timer.setInterval(self.gui_refresh_rate)

    def open_config_dialog(self):
        is_active = self.btn_stop.isEnabled()

        dialog = ConfigurationDialog(
            current_integ=self.integration_time,
            current_rate=self.sampling_rate,
            is_streaming=is_active,
            current_leds=self.current_leds,
            on_apply_callback=self.apply_hardware_config,
            parent=self
        )
        dialog.exec()

    def apply_hardware_config(self, q_integ, f_rate, delay, interval, led_mask):
        """
        Sequentially programs ESP parameters with ACK verification and pacing.
        Called directly by ConfigurationDialog's handle_apply().
        """
        self._ensure_streamer()
        if not self.streamer:
            return False, "Hardware interface not connected"

        # Parameter sequence: (Command, Expected ESP ACK)
        sequence = [
            (f"DELAY={delay}", "DELAY_UPDATED"),
            (f"INTERVAL={interval}", "INTERVAL_UPDATED"),
            (f"LEDS={led_mask}", "LEDS_UPDATED"),
        ]

        for cmd, expected_ack in sequence:
            success, resp = self.send_command_with_ack(cmd, [expected_ack], timeout_ms=1000)
            
            if not success:
                return False, f"Failed at {cmd}: {resp}"

            time.sleep(0.3)

        self.integration_time = q_integ
        self.sampling_rate = f_rate
        self.current_leds = led_mask

        return True, "Configuration successfully programmed."

    def load_pixel_mapping(self, filepath="pixel_mapping.csv"):
      """Loads wavelength mapping from CSV.

      Falls back to pixel indices (0..287) if file is missing.
      """
      if os.path.exists(filepath):
        try:
          # Assuming CSV has headers like "Pixel,Wavelength" or a single column of wavelengths
          df = pd.read_csv(filepath)
          if "Wavelength" in df.columns:
            wavelengths = df["Wavelength"].to_numpy(dtype=np.float32)
          else:
            # Fallback: assume second column or single column contains values
            wavelengths = df.iloc[:, -1].to_numpy(dtype=np.float32)

          if len(wavelengths) == self.pixels:
            print(f"[Calibration] Loaded wavelength mapping from {filepath}")
            return wavelengths
          else:
            print(
                f"[Calibration Warning] CSV pixel count ({len(wavelengths)})"
                f" mismatch with target ({self.pixels}). Using indices."
            )
        except Exception as e:
          print(f"[Calibration Error] Failed to read {filepath}: {e}")

      # Default Fallback: Index 0 to 287
      print("[Calibration] Using default pixel indices.")
      return np.arange(self.pixels, dtype=np.float32)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    pg.setConfigOptions(antialias=True)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())