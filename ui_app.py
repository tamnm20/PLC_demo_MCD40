import contextlib
import io
import struct
import sys
import time
from PyQt5.QtCore import Qt, QThread, pyqtSignal
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QButtonGroup,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from main import execute_single_line_command, get_legend_text
from melsec_uc24_api import MCD40API
from melsec_uc24_proto import ComPortConfig, MELSEC_Respond


# ==========================================
# 1. LUỒNG NỀN ĐỌC TRẠNG THÁI PLC (POLLING)
# ==========================================
class PLCPollerThread(QThread):
    status_updated = pyqtSignal(dict)
    error_occurred = pyqtSignal(str)

    def __init__(self, plc: MCD40API, interval_ms: int = 120):
        super().__init__()
        self.plc = plc
        self.interval_s = interval_ms / 1000.0
        self.running = False

    def run(self):
        self.running = True
        while self.running:
            try:
                # Đọc trực tiếp 3 bit Y0.0, Y0.1, Y0.2 bằng lệnh JR để cập nhật đèn & còi
                res_y = self.plc.read_bit_Y(0, 0, 3)
                if isinstance(res_y, MELSEC_Respond) and len(res_y.data) >= 3:
                    y0_0 = bool(res_y.data[0])
                    y0_1 = bool(res_y.data[1])
                    y0_2 = bool(res_y.data[2])
                else:
                    y0_0 = y0_1 = y0_2 = False

                # Đọc I00 ~ I10 (Chế độ hoạt động + Tọa độ 3 trục X, Y, Z)
                res_i = self.plc.read_word_I(0, 11)
                if isinstance(res_i, MELSEC_Respond) and len(res_i.data) >= 11:
                    i00 = res_i.data[0]
                    x_raw = self._to_int32(res_i.data[5], res_i.data[6])
                    y_raw = self._to_int32(res_i.data[7], res_i.data[8])
                    z_raw = self._to_int32(res_i.data[9], res_i.data[10])

                    if i00 & (1 << 8):
                        mode_text = "M.AUT"
                    elif i00 & (1 << 9):
                        mode_text = "M.ORG"
                    elif i00 & (1 << 10):
                        mode_text = "M.JOG"
                    elif i00 & (1 << 14):
                        mode_text = "M.MDI"
                    else:
                        mode_text = "M.STP"

                    payload = {
                        "y0_0": y0_0,
                        "y0_1": y0_1,
                        "y0_2": y0_2,
                        "mode": mode_text,
                        "alarm": bool(i00 & (1 << 12)),
                        "x": x_raw / 1000.0,
                        "y": y_raw / 1000.0,
                        "z": z_raw / 1000.0,
                    }
                    self.status_updated.emit(payload)
            except Exception as e:
                self.error_occurred.emit(str(e))
                time.sleep(0.5)

            time.sleep(self.interval_s)

    @staticmethod
    def _to_int32(low_word: int, high_word: int) -> int:
        raw = ((high_word & 0xFFFF) << 16) | (low_word & 0xFFFF)
        return struct.unpack("<i", struct.pack("<I", raw))[0]

    def stop(self):
        self.running = False
        self.wait()


# ==========================================
# 2. WIDGET HIỂN THỊ TỌA ĐỘ TRỤC
# ==========================================
class AxisCoordWidget(QFrame):
    def __init__(self, axis_name: str):
        super().__init__()
        self.setFixedHeight(42)
        self.setStyleSheet("""
            AxisCoordWidget {
                background-color: #262626;
                border: 1px solid #141414;
            }
        """)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 10, 0)
        layout.setSpacing(8)

        self.lbl_axis = QLabel(axis_name)
        self.lbl_axis.setFixedWidth(36)
        self.lbl_axis.setAlignment(Qt.AlignCenter)
        self.lbl_axis.setFont(QFont("Segoe UI", 13, QFont.Bold))
        self.lbl_axis.setStyleSheet("background-color: #0088DD; color: #FFFFFF; border: none;")

        self.lbl_val = QLabel("0.000")
        self.lbl_val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.lbl_val.setFont(QFont("Consolas", 17, QFont.Bold))
        self.lbl_val.setStyleSheet("color: #FFFFFF; border: none;")

        self.lbl_unit = QLabel("mm")
        self.lbl_unit.setAlignment(Qt.AlignLeft | Qt.AlignBottom)
        self.lbl_unit.setFont(QFont("Segoe UI", 11))
        self.lbl_unit.setStyleSheet("color: #CCCCCC; padding-bottom: 5px; border: none;")

        layout.addWidget(self.lbl_axis)
        layout.addWidget(self.lbl_val, 1)
        layout.addWidget(self.lbl_unit)

    def set_value(self, value: float):
        self.lbl_val.setText(f"{value:.3f}")


# ==========================================
# 3. CỬA SỔ CHÍNH GIAO DIỆN PYQT5
# ==========================================
class MCD40ControlWindow(QMainWindow):
    REG_SPEED_D = 100
    BIT_RESET_Q = (0, 2)
    JOG_BITS_Q = {
        ("X", "-"): (1, 0),
        ("X", "+"): (1, 1),
        ("Y", "-"): (1, 2),
        ("Y", "+"): (1, 3),
        ("Z", "-"): (1, 4),
        ("Z", "+"): (1, 5),
    }

    def __init__(self):
        super().__init__()
        self.plc = MCD40API()
        self.poller = None
        self.is_connected = False

        self.setWindowTitle("HMI Điều Khiển PLC Motion MCD-40")
        self.setMinimumSize(820, 640)
        self.setStyleSheet("background-color: #1E1E1E; color: #FFFFFF;")

        self._init_ui()

    def _init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)
        root_layout.setContentsMargins(14, 12, 14, 14)
        root_layout.setSpacing(10)

        # 1. Thanh kết nối Serial
        root_layout.addWidget(self._build_connection_bar())

        # 2. Khu vực điều khiển giữa (Trái: Đèn báo Y0.0..Y0.2 | Phải: Tốc độ + JOG 3 trục)
        middle_layout = QHBoxLayout()
        middle_layout.setSpacing(20)
        middle_layout.addWidget(self._build_indicator_panel(), alignment=Qt.AlignTop | Qt.AlignLeft)
        middle_layout.addStretch(1)
        middle_layout.addWidget(self._build_jog_and_speed_panel(), alignment=Qt.AlignTop | Qt.AlignRight)
        root_layout.addLayout(middle_layout)

        # 3. Thanh trạng thái chế độ & Reset
        root_layout.addWidget(self._build_status_and_reset_bar())

        # 4. Hàng tọa độ 3 trục X, Y, Z
        coord_layout = QHBoxLayout()
        coord_layout.setSpacing(6)
        self.coord_x = AxisCoordWidget("X")
        self.coord_y = AxisCoordWidget("Y")
        self.coord_z = AxisCoordWidget("Z")
        coord_layout.addWidget(self.coord_x)
        coord_layout.addWidget(self.coord_y)
        coord_layout.addWidget(self.coord_z)
        root_layout.addLayout(coord_layout)

        # 5. Khung gõ lệnh đọc/ghi thanh ghi như bản Terminal
        root_layout.addWidget(self._build_terminal_panel(), 1)

    def _build_connection_bar(self) -> QFrame:
        frame = QFrame()
        frame.setStyleSheet("background-color: #2B2B2B; border-radius: 4px; padding: 4px;")
        layout = QHBoxLayout(frame)
        layout.setContentsMargins(8, 4, 8, 4)

        lbl_com = QLabel("Cổng COM:")
        self.cmb_port = QComboBox()
        self.cmb_port.setEditable(True)
        self.cmb_port.addItems(["COM3", "COM4", "COM5", "COM6"])
        self.cmb_port.setCurrentText("COM5")
        self.cmb_port.setFixedWidth(95)
        self.cmb_port.setStyleSheet("background-color: #3C3C3C; padding: 3px;")

        lbl_baud = QLabel("Baudrate:")
        self.cmb_baud = QComboBox()
        self.cmb_baud.addItems(["9600", "19200", "38400", "57600", "115200"])
        self.cmb_baud.setCurrentText("38400")
        self.cmb_baud.setFixedWidth(95)
        self.cmb_baud.setStyleSheet("background-color: #3C3C3C; padding: 3px;")

        self.btn_connect = QPushButton("Kết nối PLC")
        self.btn_connect.setFixedWidth(120)
        self.btn_connect.setStyleSheet(
            "background-color: #007ACC; font-weight: bold; padding: 5px; border-radius: 3px;"
        )
        self.btn_connect.clicked.connect(self._toggle_connection)

        self.lbl_conn_info = QLabel("Chưa kết nối")
        self.lbl_conn_info.setStyleSheet("color: #AAAAAA; padding-left: 8px;")

        layout.addWidget(lbl_com)
        layout.addWidget(self.cmb_port)
        layout.addWidget(lbl_baud)
        layout.addWidget(self.cmb_baud)
        layout.addWidget(self.btn_connect)
        layout.addWidget(self.lbl_conn_info, 1)
        return frame

    def _build_indicator_panel(self) -> QFrame:
        panel = QFrame()
        panel.setFixedWidth(115)
        panel.setStyleSheet("background-color: #0A0A0A; border: 1px solid #333333;")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(10)

        self.ind_y00 = QLabel("Y0.0")
        self._style_indicator(self.ind_y00, is_on=False, color_type="green")

        self.ind_y01 = QLabel("🔔\nY0.1")
        self._style_indicator(self.ind_y01, is_on=False, color_type="buzzer")

        self.ind_y02 = QLabel("Y0.2")
        self._style_indicator(self.ind_y02, is_on=False, color_type="red")

        layout.addWidget(self.ind_y00)
        layout.addWidget(self.ind_y01)
        layout.addWidget(self.ind_y02)
        return panel

    def _style_indicator(self, label: QLabel, is_on: bool, color_type: str):
        label.setFixedSize(92, 78)
        label.setAlignment(Qt.AlignCenter)
        label.setFont(QFont("Segoe UI", 14, QFont.Bold))

        if color_type == "green":
            bg = "qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #2ECC71, stop:1 #1E8449)" if is_on else "#253629"
            border = "#58D68D" if is_on else "#444444"
        elif color_type == "buzzer":
            bg = "qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #52BE80, stop:1 #2E4053)" if is_on else "#3B3B3B"
            border = "#2ECC71" if is_on else "#666666"
        else:  # red (Y0.2)
            bg = "qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #FF3B30, stop:1 #922B21)" if is_on else "#3B2222"
            border = "#FF8A80" if is_on else "#444444"

        label.setStyleSheet(f"""
            background-color: {bg};
            color: #FFFFFF;
            border: 3px solid {border};
            border-radius: 10px;
        """)

    def _build_jog_and_speed_panel(self) -> QFrame:
        panel = QFrame()
        panel.setStyleSheet("background-color: #7A7A7A; border: 2px solid #555555;")
        main_vbox = QVBoxLayout(panel)
        main_vbox.setContentsMargins(6, 6, 6, 6)
        main_vbox.setSpacing(6)

        speed_hbox = QHBoxLayout()
        speed_hbox.setSpacing(4)
        self.speed_group = QButtonGroup(self)
        self.speed_group.setExclusive(True)

        for pct in (10, 50, 100, 150):
            btn = QPushButton(f"{pct}%")
            btn.setCheckable(True)
            btn.setFixedSize(64, 50)
            btn.setFont(QFont("Segoe UI", 11, QFont.Bold))
            btn.setStyleSheet("""
                QPushButton {
                    background-color: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #ECECEC, stop:1 #B5B5B5);
                    color: #111111;
                    border: 2px solid #4A4A4A;
                }
                QPushButton:checked {
                    background-color: #0088DD;
                    color: #FFFFFF;
                    border: 2px solid #FFFFFF;
                }
            """)
            if pct == 100:
                btn.setChecked(True)
            btn.clicked.connect(lambda _, v=pct: self._on_set_feed_speed(v))
            self.speed_group.addButton(btn, pct)
            speed_hbox.addWidget(btn)

        lbl_feed = QLabel("Feed\nSpeed")
        lbl_feed.setFixedSize(64, 50)
        lbl_feed.setAlignment(Qt.AlignCenter)
        lbl_feed.setFont(QFont("Segoe UI", 11, QFont.Bold))
        lbl_feed.setStyleSheet("color: #111111; border: none;")
        speed_hbox.addWidget(lbl_feed)
        main_vbox.addLayout(speed_hbox)

        grid = QGridLayout()
        grid.setSpacing(6)
        for row_idx, axis in enumerate(("X", "Y", "Z")):
            lbl_axis = QLabel(axis)
            lbl_axis.setFixedSize(96, 58)
            lbl_axis.setAlignment(Qt.AlignCenter)
            lbl_axis.setFont(QFont("Segoe UI", 15, QFont.Bold))
            lbl_axis.setStyleSheet("background-color: #FFFFFF; color: #777777; border: 1px solid #999999;")

            grid.addWidget(lbl_axis, row_idx, 0)
            grid.addWidget(self._create_jog_button("—", axis, "-"), row_idx, 1)
            grid.addWidget(self._create_jog_button("+", axis, "+"), row_idx, 2)

        main_vbox.addLayout(grid)
        return panel

    def _create_jog_button(self, symbol: str, axis: str, direction: str) -> QPushButton:
        btn = QPushButton(symbol)
        btn.setFixedSize(96, 58)
        btn.setFont(QFont("Arial", 22, QFont.Bold))
        btn.setStyleSheet("""
            QPushButton { background-color: #2689B8; color: #FFFFFF; border: 1px solid #1B6487; }
            QPushButton:pressed { background-color: #165978; }
        """)
        btn.pressed.connect(lambda: self._on_jog_press(axis, direction, 1))
        btn.released.connect(lambda: self._on_jog_press(axis, direction, 0))
        return btn

    def _build_status_and_reset_bar(self) -> QFrame:
        bar = QFrame()
        bar.setFixedHeight(46)
        bar.setStyleSheet("background-color: #000000; border: 1px solid #333333;")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(14, 4, 14, 4)

        self.lbl_mode = QLabel("M.ORG")
        self.lbl_mode.setFont(QFont("Segoe UI", 16))
        self.lbl_mode.setStyleSheet("color: #FFFFFF; border: none;")

        self.btn_reset = QPushButton("RESET")
        self.btn_reset.setFixedSize(165, 34)
        self.btn_reset.setFont(QFont("Segoe UI", 14, QFont.Bold))
        self.btn_reset.setStyleSheet("""
            QPushButton { background-color: #000000; color: #FFFFFF; border: 2px solid #D68910; }
            QPushButton:pressed { background-color: #D68910; color: #000000; }
        """)
        self.btn_reset.pressed.connect(lambda: self._on_reset_pulse(1))
        self.btn_reset.released.connect(lambda: self._on_reset_pulse(0))

        layout.addWidget(self.lbl_mode)
        layout.addStretch(1)
        layout.addWidget(self.btn_reset)
        return bar

    # ------------------------------------------
    # KHỐI 5: Ô GÕ LỆNH ĐỌC / GHI NHƯ BẢN TERMINAL
    # ------------------------------------------
    def _build_terminal_panel(self) -> QFrame:
        panel = QFrame()
        panel.setStyleSheet("background-color: #121212; border: 1px solid #3C3C3C; border-radius: 4px;")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(8, 6, 8, 8)
        layout.setSpacing(6)

        header_layout = QHBoxLayout()
        lbl_title = QLabel("TERMINAL ĐỌC / GHI THANH GHI TRỰC TIẾP")
        lbl_title.setFont(QFont("Segoe UI", 9, QFont.Bold))
        lbl_title.setStyleSheet("color: #4FC1FF; border: none;")

        btn_help = QPushButton("Hướng dẫn (HELP)")
        btn_help.setFixedWidth(125)
        btn_help.setStyleSheet("background-color: #333333; padding: 3px; border: 1px solid #555555;")
        btn_help.clicked.connect(lambda: self._run_command("HELP"))

        btn_clear = QPushButton("Xóa log")
        btn_clear.setFixedWidth(75)
        btn_clear.setStyleSheet("background-color: #333333; padding: 3px; border: 1px solid #555555;")
        btn_clear.clicked.connect(lambda: self.txt_terminal_out.clear())

        header_layout.addWidget(lbl_title)
        header_layout.addStretch(1)
        header_layout.addWidget(btn_help)
        header_layout.addWidget(btn_clear)
        layout.addLayout(header_layout)

        self.txt_terminal_out = QTextEdit()
        self.txt_terminal_out.setReadOnly(True)
        self.txt_terminal_out.setFont(QFont("Consolas", 10))
        self.txt_terminal_out.setStyleSheet("""
            background-color: #0A0A0A;
            color: #D4D4D4;
            border: 1px solid #2A2A2A;
            padding: 4px;
        """)
        self.txt_terminal_out.setPlaceholderText(
            "Kết quả đọc/ghi hiển thị tại đây... (Nhập 'HELP' để xem bảng chú giải)"
        )
        layout.addWidget(self.txt_terminal_out, 1)

        input_layout = QHBoxLayout()
        lbl_prompt = QLabel("MCD-40 >")
        lbl_prompt.setFont(QFont("Consolas", 11, QFont.Bold))
        lbl_prompt.setStyleSheet("color: #2ECC71; border: none;")

        self.txt_cmd_input = QLineEdit()
        self.txt_cmd_input.setFont(QFont("Consolas", 11))
        self.txt_cmd_input.setPlaceholderText("Ví dụ: W Y B 0.2 1   |   R D W 0 5   |   W L W 0 0x00010002")
        self.txt_cmd_input.setStyleSheet("""
            background-color: #252526;
            color: #FFFFFF;
            border: 1px solid #007ACC;
            padding: 5px;
        """)
        self.txt_cmd_input.returnPressed.connect(self._on_submit_command)

        btn_send = QPushButton("Gửi lệnh")
        btn_send.setFixedWidth(95)
        btn_send.setStyleSheet(
            "background-color: #2E7D32; color: #FFFFFF; font-weight: bold; padding: 6px; border: none;"
        )
        btn_send.clicked.connect(self._on_submit_command)

        input_layout.addWidget(lbl_prompt)
        input_layout.addWidget(self.txt_cmd_input, 1)
        input_layout.addWidget(btn_send)
        layout.addLayout(input_layout)
        return panel

    def _on_submit_command(self):
        cmd = self.txt_cmd_input.text().strip()
        if not cmd:
            return
        self.txt_cmd_input.clear()
        self._run_command(cmd)

    def _run_command(self, cmd: str):
        self.txt_terminal_out.append(f"<span style='color:#2ECC71;'><b>MCD-40 &gt;</b> {cmd}</span>")
        cmd_upper = cmd.upper()

        if cmd_upper in ("CLEAR", "CLS"):
            self.txt_terminal_out.clear()
            return
        if cmd_upper in ("HELP", "?"):
            self.txt_terminal_out.append(f"<pre style='color:#9CDCFE;'>{get_legend_text()}</pre>")
            return
        if not self.is_connected:
            self.txt_terminal_out.append("<span style='color:#F44336;'>[LỖI] Chưa kết nối tới PLC!</span>")
            return

        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                execute_single_line_command(self.plc, cmd)
            output = buf.getvalue().rstrip()
            if output:
                self.txt_terminal_out.append(f"<pre style='color:#E0E0E0;'>{output}</pre>")
        except Exception as e:
            self.txt_terminal_out.append(f"<span style='color:#F44336;'>[LỖI THỰC THI]: {e}</span>")

    # ==========================================
    # 4. SỰ KIỆN KẾT NỐI & ĐIỀU KHIỂN
    # ==========================================
    def _toggle_connection(self):
        if not self.is_connected:
            cfg = ComPortConfig(
                port=self.cmb_port.currentText().strip(),
                baudrate=self.cmb_baud.currentText().strip(),
                data_bits="8",
                parity="None",
                stop_bits="1",
            )
            if self.plc.connect(cfg):
                self.is_connected = True
                self.btn_connect.setText("Ngắt kết nối")
                self.btn_connect.setStyleSheet(
                    "background-color: #C0392B; font-weight: bold; padding: 5px; border-radius: 3px;"
                )
                self.lbl_conn_info.setText(f"Đang kết nối {cfg.port} ({cfg.baudrate} bps)")
                self.lbl_conn_info.setStyleSheet("color: #2ECC71; padding-left: 8px;")

                self.poller = PLCPollerThread(self.plc, interval_ms=120)
                self.poller.status_updated.connect(self._update_ui_from_plc)
                self.poller.error_occurred.connect(self._handle_polling_error)
                self.poller.start()
            else:
                QMessageBox.critical(self, "Lỗi kết nối", f"Không thể mở cổng {cfg.port}!")
        else:
            if self.poller:
                self.poller.stop()
                self.poller = None
            self.plc.disconnect()
            self.is_connected = False
            self.btn_connect.setText("Kết nối PLC")
            self.btn_connect.setStyleSheet(
                "background-color: #007ACC; font-weight: bold; padding: 5px; border-radius: 3px;"
            )
            self.lbl_conn_info.setText("Đã ngắt kết nối")
            self.lbl_conn_info.setStyleSheet("color: #AAAAAA; padding-left: 8px;")

    def _update_ui_from_plc(self, data: dict):
        self._style_indicator(self.ind_y00, data["y0_0"], "green")
        self._style_indicator(self.ind_y01, data["y0_1"], "buzzer")
        self._style_indicator(self.ind_y02, data["y0_2"], "red")

        self.lbl_mode.setText(data["mode"])
        if data["alarm"]:
            self.lbl_mode.setStyleSheet("color: #FF4444; font-weight: bold; border: none;")
        else:
            self.lbl_mode.setStyleSheet("color: #FFFFFF; border: none;")

        self.coord_x.set_value(data["x"])
        self.coord_y.set_value(data["y"])
        self.coord_z.set_value(data["z"])

    def _handle_polling_error(self, err_msg: str):
        self.lbl_conn_info.setText(f"Cảnh báo truyền thông: {err_msg}")
        self.lbl_conn_info.setStyleSheet("color: #F39C12; padding-left: 8px;")

    def _on_set_feed_speed(self, speed_pct: int):
        if not self.is_connected:
            return
        try:
            self.plc.write_word_D(self.REG_SPEED_D, speed_pct)
            self.lbl_conn_info.setText(f"Đã đặt tốc độ Feed Speed = {speed_pct}% (D{self.REG_SPEED_D})")
        except Exception as e:
            QMessageBox.warning(self, "Lỗi ghi tốc độ", str(e))

    def _on_jog_press(self, axis: str, direction: str, state: int):
        if not self.is_connected:
            return
        word_idx, bit_idx = self.JOG_BITS_Q[(axis, direction)]
        try:
            self.plc.write_bit_Q(word_idx, bit_idx, state)
        except Exception as e:
            self.lbl_conn_info.setText(f"Lỗi JOG {axis}{direction}: {e}")

    def _on_reset_pulse(self, state: int):
        if not self.is_connected:
            return
        word_idx, bit_idx = self.BIT_RESET_Q
        try:
            self.plc.write_bit_Q(word_idx, bit_idx, state)
        except Exception as e:
            self.lbl_conn_info.setText(f"Lỗi gửi lệnh RESET: {e}")

    def closeEvent(self, event):
        if self.poller:
            self.poller.stop()
        if self.is_connected:
            self.plc.disconnect()
        event.accept()


def main():
    app = QApplication(sys.argv)
    window = MCD40ControlWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()