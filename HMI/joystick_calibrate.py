# -*- coding: utf-8 -*-
"""
单摇杆遥控器 · 摇杆标定工具（PySide6）
================================================================================
通信协议：Doc/通信协议_单摇杆遥控器_V1.1.md
          MODBUS CRC16、低字节先发，帧 = A5 5A | 地址 | LEN | 功能码 | SEQ | 数据 | CRC

使用流程：
    1. 用 USB-485 转接器接遥控器的 RS485 侧，115200-8N1，打开串口；
    2. 点"进入配置模式"（遥控器改发 0x02，上报 ADC 原始值+滤波值）；
       收到第一帧 0x02 后开始 10 秒自动采集：该帧记为中位，10 秒内自动统计
       X/Y 最小值/最大值并填入标定点；采集时先保持摇杆居中，再把摇杆推到极限；
    3. 如需微调，可对单个点再点"记录"（取多帧、去极值后平均）；
    4. 点"写入标定"把参数写进遥控器 Flash（掉电保持）；
    5. 点"退出配置模式"恢复控制帧发送。

必须知道的三件事：
    * 进入配置模式后遥控器不再发 0x01，AGV 会判定失联并停车——标定时设备必须静止；
    * 遥控器在配置模式下 60 秒收不到下行帧会自动退出，本工具每 30 秒自动补一帧 0x10 保活；
    * 标定用的是遥控器滤波后的值（filtX/filtY），固件做映射时用的正是这个值。

依赖：pip install PySide6 pyserial
运行：python joystick_calibrate.py
"""

import datetime
import struct
import sys
import threading
import time
from typing import Optional

import serial
from serial.tools import list_ports

from PySide6.QtCore import QThread, Qt, QTimer, Signal, Slot
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (
    QApplication, QComboBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QPushButton,
    QSizePolicy, QSpinBox, QVBoxLayout, QWidget,
)

# ============================================================================
# 协议层
# ============================================================================
HEAD0, HEAD1 = 0xA5, 0x5A
FRAME_MAX_LEN = 32                 # LEN 字段上限
ADC_FULL_SCALE = 4095

FC_CTRL = 0x01                     # 上行：控制帧
FC_CFG_REPORT = 0x02               # 上行：配置上报
FC_ENTER_CFG = 0x10                # 下行：进入配置模式
FC_EXIT_CFG = 0x11                 # 下行：退出配置模式
FC_WRITE_CALIB = 0x20              # 下行：写标定参数
FC_FACTORY_RESET = 0x21            # 下行：恢复出厂
FC_READ_CALIB = 0x30               # 下行：读标定参数

ACK_CODES = (0x81, 0x90, 0x91, 0xA0, 0xA1, 0xB0)

STATUS_TEXT = {
    0x00: "成功",
    0x01: "功能码不支持",
    0x02: "数据长度错误",
    0x03: "参数越界",
    0x04: "CRC 错误",
    0x05: "当前模式不允许",
    0x06: "忙",
    0x08: "Flash 写入/校验失败",
    0xFF: "未知错误",
}

DEFAULT_CALIB = dict(xMin=0, xMid=2048, xMax=4095,
                     yMin=0, yMid=2048, yMax=4095, deadzone=30)
CALIB_MIN_GAP = 50                 # 与固件 CALIB_MIN_GAP 一致

# 协议字段名 -> 界面控件属性名
POINT_ATTR = {
    "xMin": "x_min", "xMid": "x_mid", "xMax": "x_max",
    "yMin": "y_min", "yMid": "y_mid", "yMax": "y_max",
}


def crc16(data: bytes) -> int:
    """MODBUS CRC16，与固件 Tools/mb_crc16.c 逐位等价。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def build_frame(addr: int, fc: int, seq: int, data: bytes = b"") -> bytes:
    payload = bytes([fc, seq]) + data
    raw = bytes([HEAD0, HEAD1, addr & 0x3F, len(payload)]) + payload   # 当前 6 位拨码
    crc = crc16(raw)
    return raw + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def decode_frame(raw: bytes) -> Optional[dict]:
    """把已通过 CRC 校验的整帧解成 dict。"""
    ln = raw[3]
    frame = dict(raw=raw, addr=raw[2], fc=raw[4], seq=raw[5], data=raw[6:4 + ln])
    data = frame["data"]
    try:
        if frame["fc"] == FC_CTRL and len(data) == 7:
            frame.update(zip(("x", "y", "key", "vbat"), struct.unpack("<hhBH", data)))
        elif frame["fc"] == FC_CFG_REPORT and len(data) == 12:
            frame.update(zip(("x_raw", "y_raw", "x_f", "y_f", "vbat", "key", "dip"),
                             struct.unpack("<HHhhHBB", data)))
        elif frame["fc"] in ACK_CODES and len(data) >= 1:
            frame["status"] = data[0]
            if frame["fc"] == 0xB0 and len(data) == 15:
                (st, x0, x1, x2, y0, y1, y2, dz, valid) = struct.unpack("<BHHHHHHBB", data)
                frame.update(status=st, valid=valid, deadzone=dz,
                             xMin=x0, xMid=x1, xMax=x2, yMin=y0, yMid=y1, yMax=y2)
    except struct.error:
        pass
    return frame


def map_axis(raw: int, mn: int, mid: int, mx: int, deadzone: int) -> int:
    """与固件 calib.c 的映射逻辑一致，输出 -1000~+1000（0.1%）。"""
    if mid <= mn + CALIB_MIN_GAP or mx <= mid + CALIB_MIN_GAP:
        return 0
    if raw >= mid:
        out = (raw - mid) * 1000 // (mx - mid)
    else:
        out = -((mid - raw) * 1000 // (mid - mn))
    out = max(-1000, min(1000, out))
    if -deadzone < out < deadzone:
        out = 0
    return out


def hex_str(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


# ============================================================================
# 串口线程
# ============================================================================
class SerialWorker(QThread):
    """QThread 子类：run() 里 3ms 轮询读串口，收到完整帧就发信号。

    不用 QTimer，避免跨线程操作定时器的坑；读写都加锁，UI 线程可以直接 send()。
    """

    frameReceived = Signal(dict)
    stateChanged = Signal(bool, str)
    errorReport = Signal(str)

    def __init__(self) -> None:
        super().__init__()
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.crcErrs = 0
        self.lenErrs = 0

    # ---------------- 生命周期 ----------------
    def start_port(self, port: str, baud: int) -> bool:
        try:
            self._ser = serial.Serial(port, baud, timeout=0,
                                      bytesize=8, parity="N", stopbits=1)
        except Exception as exc:
            self.stateChanged.emit(False, f"打开失败：{exc}")
            return False
        self._stop.clear()
        self.start()
        self.stateChanged.emit(True, f"已连接 {port} @ {baud}")
        return True

    def stop(self) -> None:
        self._stop.set()
        self.wait(1500)
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
        self.stateChanged.emit(False, "已断开")

    def send(self, data: bytes) -> None:
        with self._lock:
            if self._ser is None or not self._ser.is_open:
                self.errorReport.emit("串口未打开，命令未发送")
                return
            try:
                self._ser.write(data)
            except Exception as exc:
                self.errorReport.emit(f"发送失败：{exc}")

    # ---------------- 线程主体 ----------------
    def run(self) -> None:
        buf = bytearray()
        while not self._stop.is_set():
            chunk = b""
            with self._lock:
                if self._ser is not None and self._ser.is_open:
                    try:
                        waiting = self._ser.in_waiting
                        chunk = self._ser.read(waiting) if waiting else b""
                    except Exception as exc:
                        self.errorReport.emit(f"读取失败：{exc}")
                        self._stop.set()
            if chunk:
                buf.extend(chunk)
                self._parse(buf)
            self.msleep(3)

    def _parse(self, buf: bytearray) -> None:
        while True:
            idx = buf.find(b"\xA5\x5A")
            if idx < 0:
                if len(buf) > 1:            # 留最后 1 字节，可能是下一帧的 0xA5
                    del buf[:-1]
                return
            if idx:
                del buf[:idx]
            if len(buf) < 4:
                return

            ln = buf[3]
            if ln < 2 or ln > FRAME_MAX_LEN:
                self.lenErrs += 1
                del buf[0]
                continue

            total = ln + 6
            if len(buf) < total:
                return

            raw = bytes(buf[:total])
            if crc16(raw[:4 + ln]) != (raw[4 + ln] | (raw[5 + ln] << 8)):
                self.crcErrs += 1
                del buf[0]
                continue

            del buf[:total]
            frame = decode_frame(raw)
            if frame:
                self.frameReceived.emit(frame)


# ============================================================================
# 摇杆示波器（自绘，不依赖 matplotlib）
# ============================================================================
class ScopeWidget(QWidget):
    """0~4095 的方形视场：显示当前点、轨迹、中位、标定边界、死区。"""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(320, 320)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._point = (2048, 2048)
        self._mid: Optional[tuple] = None
        self._limits: Optional[tuple] = None           # (xmin, xmax, ymin, ymax)
        self._deadzone = 0
        self._trail: list = []
        self._active = False

    def set_point(self, x_raw: int, y_raw: int) -> None:
        self._point = (max(0, min(ADC_FULL_SCALE, x_raw)),
                       max(0, min(ADC_FULL_SCALE, y_raw)))
        self._trail.append(self._point)
        if len(self._trail) > 80:
            del self._trail[:-80]
        self._active = True
        self.update()

    def clear_trail(self) -> None:
        self._trail.clear()
        self.update()

    def set_mid(self, x_mid: Optional[int], y_mid: Optional[int]) -> None:
        self._mid = (x_mid, y_mid) if None not in (x_mid, y_mid) else None
        self.update()

    def set_limits(self, limits: Optional[tuple]) -> None:
        self._limits = limits
        self.update()

    def set_deadzone(self, deadzone: int) -> None:
        self._deadzone = deadzone
        self.update()

    def set_inactive(self) -> None:
        self._active = False
        self._trail.clear()
        self.update()

    # ---------------- 绘制 ----------------
    def paintEvent(self, event) -> None:                # noqa: N802
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        margin_l, margin_b, margin_t = 40, 30, 26
        size = max(120, min(self.width() - margin_l - 10,
                            self.height() - margin_b - margin_t))
        ox = (self.width() - size) // 2 + 4
        oy = margin_t

        def px(x_raw: float) -> "float":
            return ox + x_raw / ADC_FULL_SCALE * size

        def py(y_raw: float) -> "float":
            return oy + size - y_raw / ADC_FULL_SCALE * size

        painter.fillRect(ox, oy, size, size, QColor(22, 26, 31))
        painter.setPen(QPen(QColor(58, 66, 78), 1))
        painter.drawRect(ox, oy, size, size)

        painter.setPen(QPen(QColor(44, 51, 61), 1))
        for i in range(1, 8):
            gx = int(ox + size * i / 8)
            gy = int(oy + size * i / 8)
            painter.drawLine(gx, oy, gx, oy + size)
            painter.drawLine(ox, gy, ox + size, gy)

        painter.setPen(QPen(QColor(70, 80, 95), 1, Qt.PenStyle.DashLine))
        painter.drawLine(int(ox + size / 2), oy, int(ox + size / 2), oy + size)
        painter.drawLine(ox, int(oy + size / 2), ox + size, int(oy + size / 2))

        # 标定边界
        if self._limits and self._mid:
            xmin, xmax, ymin, ymax = self._limits
            xm, ym = self._mid
            painter.setPen(QPen(QColor(230, 160, 70), 1, Qt.PenStyle.DashLine))
            painter.drawRect(int(px(xmin)), int(py(ymax)),
                             int(px(xmax) - px(xmin)), int(py(ymin) - py(ymax)))
            painter.setBrush(QColor(230, 160, 70))
            for xr, yr in ((xmin, ym), (xmax, ym), (xm, ymin), (xm, ymax)):
                painter.drawEllipse(int(px(xr)) - 3, int(py(yr)) - 3, 6, 6)
            painter.setBrush(Qt.BrushStyle.NoBrush)

        # 死区框
        if self._mid and self._limits and self._deadzone:
            xm, ym = self._mid
            xmin, xmax, ymin, ymax = self._limits
            dzx = int((xmax - xm) * self._deadzone / 1000) if xmax > xm else 0
            dzy = int((ymax - ym) * self._deadzone / 1000) if ymax > ym else 0
            painter.setPen(QPen(QColor(90, 160, 120), 1))
            painter.drawRect(int(px(xm - dzx)), int(py(ym + dzy)),
                             int(px(xm + dzx) - px(xm - dzx)),
                             int(py(ym - dzy) - py(ym + dzy)))

        # 中位十字
        if self._mid:
            painter.setPen(QPen(QColor(120, 200, 255), 1))
            cx, cy = int(px(self._mid[0])), int(py(self._mid[1]))
            painter.drawLine(cx - 5, cy, cx + 5, cy)
            painter.drawLine(cx, cy - 5, cx, cy + 5)

        # 轨迹（越旧越淡）
        if self._active and len(self._trail) > 1:
            total = len(self._trail)
            for i, (tx, ty) in enumerate(self._trail[:-1]):
                alpha = int(40 + 140 * i / total)
                painter.setPen(QPen(QColor(90, 190, 255, alpha), 1))
                painter.drawEllipse(int(px(tx)) - 1, int(py(ty)) - 1, 2, 2)

        # 当前点
        if self._active:
            cx, cy = int(px(self._point[0])), int(py(self._point[1]))
            painter.setPen(QPen(QColor(255, 255, 255), 2))
            painter.drawLine(cx - 7, cy, cx + 7, cy)
            painter.drawLine(cx, cy - 7, cx, cy + 7)
            painter.setPen(QPen(QColor(255, 200, 60), 2))
            painter.drawEllipse(cx - 5, cy - 5, 10, 10)
            painter.setPen(QColor(220, 230, 240))
            painter.setFont(QFont("Consolas", 9))
            painter.drawText(cx + 10, cy - 8, f"{self._point[0]},{self._point[1]}")

        # 坐标刻度
        painter.setPen(QColor(130, 140, 155))
        painter.setFont(QFont("Consolas", 8))
        painter.drawText(ox - 2, oy + size + 16, "0")
        painter.drawText(int(ox + size / 2) - 12, oy + size + 16, "2048")
        painter.drawText(ox + size - 20, oy + size + 16, "4095")
        painter.drawText(4, oy + size + 4, "0")
        painter.drawText(4, int(oy + size / 2) + 4, "2048")
        painter.drawText(4, oy + 8, "4095")
        painter.drawText(ox, 16, "X →")

        if not self._active:
            painter.setPen(QColor(150, 160, 175))
            painter.setFont(QFont("Microsoft YaHei", 10))
            painter.drawText(ox, int(oy + size / 2 + 40),
                             "进入配置模式后显示 ADC 轨迹")


# ============================================================================
# 主窗口
# ============================================================================
class MainWindow(QMainWindow):
    SAMPLE_COUNT = 15                 # 每个标定点采多少帧（100ms 一帧 ≈ 1.5s）
    KEEPALIVE_MS = 30000              # 固件 60s 无下行帧自动退出配置模式，这里 30s 保活
    AUTO_CALIB_SECONDS = 10.0         # 进入配置模式后自动采集 ADC 的时长
    AUTO_WAIT_TIMEOUT = 3.0           # 等待第一帧 0x02 的超时时间
    ENTER_CFG_RETRIES = 2             # 没收到 0x90 时重发 0x10 的次数（LoRa 启动配置期间会丢帧）

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("单摇杆遥控器 · 摇杆标定工具")
        self.resize(1140, 800)

        self.seq = 0
        self.connected = False
        self.config_mode = False
        self.tx_count = 0
        self.rx_count = 0
        self.rate_hz = 0.0
        self._rate_frames = 0
        self._last_point: Optional[tuple] = None
        self._collect: Optional[list] = None
        self._collect_need = 0
        self._collect_kind = ""
        self._warned_config = False

        # 进入配置模式后的 10 秒自动采集
        self._auto_pending = False        # 已发 0x10，等待第一帧 0x02
        self._auto_wait_start = 0.0
        self._auto_active = False         # 收到首帧 0x02，10 秒计时中
        self._auto_start = 0.0
        self._auto_samples: list[tuple[int, int]] = []
        self._auto_mid: Optional[tuple[int, int]] = None
        self._enter_ack_ok = False        # 是否收到 0x90 成功应答
        self._enter_retry = 0             # 已重发 0x10 的次数

        self._build_ui()
        self._build_worker()
        self.refresh_ports()
        self.update_stats()

    # ---------------- UI ----------------
    def _build_ui(self) -> None:
        central = QWidget()
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 12, 12, 8)
        root.setSpacing(10)

        # 连接栏
        bar = QHBoxLayout()
        bar.setSpacing(8)
        bar.addWidget(QLabel("串口"))
        self.port_box = QComboBox()
        self.port_box.setMinimumWidth(250)
        bar.addWidget(self.port_box)
        self.refresh_btn = QPushButton("刷新")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        bar.addWidget(self.refresh_btn)

        bar.addWidget(QLabel("波特率"))
        self.baud_box = QComboBox()
        self.baud_box.addItems(["115200", "9600", "19200", "57600", "230400"])
        self.baud_box.setEditable(True)
        self.baud_box.setFixedWidth(100)
        bar.addWidget(self.baud_box)

        bar.addWidget(QLabel("遥控器地址"))
        self.addr_spin = QSpinBox()
        self.addr_spin.setRange(1, 63)
        self.addr_spin.setValue(1)
        self.addr_spin.setToolTip(
            "6 位拨码开关 TW1~TW6 组成的值（1~63，0 会被固件按 1 处理）")
        bar.addWidget(self.addr_spin)

        self.connect_btn = QPushButton("打开串口")
        self.connect_btn.setFixedWidth(110)
        self.connect_btn.clicked.connect(self.toggle_connection)
        bar.addWidget(self.connect_btn)

        self.state_label = QLabel("未连接")
        self.state_label.setStyleSheet("color:#8b93a1;")
        bar.addWidget(self.state_label, 1)
        root.addLayout(bar)

        # 主体
        body = QHBoxLayout()
        body.setSpacing(12)

        left = QVBoxLayout()
        left.setSpacing(8)
        self.scope = ScopeWidget()
        left.addWidget(self.scope, 1)
        self.readout = QLabel()
        self.readout.setTextFormat(Qt.TextFormat.RichText)
        self.readout.setMinimumHeight(96)
        self.readout.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft)
        left.addWidget(self.readout)
        body.addLayout(left, 3)

        right = QVBoxLayout()
        right.setSpacing(10)

        # 模式
        mode_box = QGroupBox("配置模式")
        mode_layout = QVBoxLayout(mode_box)
        mode_layout.setSpacing(6)
        mode_row = QHBoxLayout()
        self.enter_btn = QPushButton("进入配置模式")
        self.enter_btn.clicked.connect(self.enter_config)
        self.enter_btn.setEnabled(False)
        self.exit_btn = QPushButton("退出配置模式")
        self.exit_btn.clicked.connect(self.exit_config)
        self.exit_btn.setEnabled(False)
        mode_row.addWidget(self.enter_btn)
        mode_row.addWidget(self.exit_btn)
        mode_layout.addLayout(mode_row)
        self.mode_label = QLabel("当前：正常模式（遥控器在发控制帧）")
        self.mode_label.setWordWrap(True)
        mode_layout.addWidget(self.mode_label)

        self.auto_progress = QProgressBar()
        self.auto_progress.setRange(0, 100)
        self.auto_progress.setValue(0)
        self.auto_progress.setFormat("自动采集 %p%")
        self.auto_progress.setToolTip(
            "点击“进入配置模式”后自动采集 10 秒 ADC：\n"
            "第一帧作为中位，10 秒内 X/Y 的最小值/最大值自动填入标定点。")
        self.auto_progress.setVisible(False)
        mode_layout.addWidget(self.auto_progress)
        right.addWidget(mode_box)

        # 标定点
        point_box = QGroupBox("标定点采集（数值为 ADC 原始值 0~4095）")
        grid = QGridLayout(point_box)
        grid.setSpacing(6)
        self.x_min = self._spin(0)
        self.x_mid = self._spin(2048)
        self.x_max = self._spin(4095)
        self.y_min = self._spin(0)
        self.y_mid = self._spin(2048)
        self.y_max = self._spin(4095)
        rows = [
            ("X 最小", self.x_min, "xMin", self.SAMPLE_COUNT),
            ("X 中位", self.x_mid, "xMid", 30),
            ("X 最大", self.x_max, "xMax", self.SAMPLE_COUNT),
            ("Y 最小", self.y_min, "yMin", self.SAMPLE_COUNT),
            ("Y 中位", self.y_mid, "yMid", 30),
            ("Y 最大", self.y_max, "yMax", self.SAMPLE_COUNT),
        ]
        for row, (name, spin, key, count) in enumerate(rows):
            grid.addWidget(QLabel(name), row, 0)
            grid.addWidget(spin, row, 1)
            btn = QPushButton("记录")
            btn.clicked.connect(lambda _=False, k=key, c=count: self.record_point(k, c))
            grid.addWidget(btn, row, 2)

        grid.addWidget(QLabel("死区 (0.1%)"), 6, 0)
        self.deadzone = QSpinBox()
        self.deadzone.setRange(0, 100)
        self.deadzone.setValue(30)
        self.deadzone.setToolTip("30 = 3%：摇杆回中时输出 0，用来吞掉电位器误差")
        self.deadzone.valueChanged.connect(self._refresh_scope_marks)
        # self.deadzone.valueChanged.connect(self.update_preview)
        grid.addWidget(self.deadzone, 6, 1)
        grid.addWidget(QLabel("推荐 30"), 6, 2)
        right.addWidget(point_box)

        # 操作
        action_box = QGroupBox("操作")
        action_layout = QVBoxLayout(action_box)
        action_layout.setSpacing(6)
        self.write_btn = QPushButton("写入标定（0x20）")
        self.write_btn.clicked.connect(self.write_calib)
        self.write_btn.setEnabled(False)
        action_layout.addWidget(self.write_btn)
        row2 = QHBoxLayout()
        self.read_btn = QPushButton("读取当前标定（0x30）")
        self.read_btn.clicked.connect(self.read_calib)
        self.read_btn.setEnabled(False)
        row2.addWidget(self.read_btn)
        self.reset_btn = QPushButton("恢复出厂（0x21）")
        self.reset_btn.clicked.connect(self.factory_reset)
        self.reset_btn.setEnabled(False)
        row2.addWidget(self.reset_btn)
        action_layout.addLayout(row2)
        right.addWidget(action_box)

        self.preview = QLabel("标定后输出　X=--　Y=--")
        self.preview.setMinimumHeight(38)
        right.addWidget(self.preview)

        hint = QLabel(
            "收到首帧 0x02 后自动采集 10 秒：先保持摇杆居中，再把摇杆推到各方向极限；"
            "手动记录时保持静止约 1.5 秒。中位与最小/最大间距必须大于 50。")
        hint.setWordWrap(True)
        right.addWidget(hint)
        right.addStretch(1)
        body.addLayout(right, 2)
        root.addLayout(body, 1)

        # 日志
        log_box = QGroupBox("通信日志")
        log_layout = QVBoxLayout(log_box)
        log_layout.setContentsMargins(6, 6, 6, 6)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(3000)
        self.log_view.setFont(QFont("Consolas", 9))
        self.log_view.setMinimumHeight(150)
        log_layout.addWidget(self.log_view)
        log_bar = QHBoxLayout()
        self.stats_label = QLabel()
        log_bar.addWidget(self.stats_label, 1)
        clear_btn = QPushButton("清空日志")
        clear_btn.setFixedWidth(96)
        clear_btn.clicked.connect(self.log_view.clear)
        log_bar.addWidget(clear_btn)
        log_layout.addLayout(log_bar)
        root.addWidget(log_box)

        self.setCentralWidget(central)
        self.setStyleSheet("""
            QWidget { background:#1b1f24; color:#cfd6e0;
                      font-family:"Microsoft YaHei","Segoe UI"; font-size:12px; }
            QGroupBox { border:1px solid #2f3742; border-radius:6px;
                        margin-top:10px; padding:8px 8px 6px 8px; }
            QGroupBox::title { subcontrol-origin:margin; left:8px; padding:0 4px;
                               color:#8ea4bd; }
            QPushButton { background:#2a323c; border:1px solid #3a4552;
                          border-radius:5px; padding:6px 10px; }
            QPushButton:hover { background:#333d49; }
            QPushButton:pressed { background:#242b34; }
            QPushButton:disabled { color:#5b6470; background:#222831; }
            QComboBox, QSpinBox, QPlainTextEdit {
                background:#161a1f; border:1px solid #2f3742; border-radius:5px;
                padding:4px 6px; }
            QProgressBar { background:#161a1f; border:1px solid #2f3742;
                           border-radius:5px; text-align:center; color:#cfd6e0;
                           min-height:18px; }
            QProgressBar::chunk { background:#3b82f6; border-radius:4px; }
            QLabel { background:transparent; color:#cfd6e0; }
            QLabel#readout { background:#161a1f; border:1px solid #2f3742;
                             border-radius:6px; padding:8px; color:#cfd6e0;
                             font-family:Consolas; }
            QLabel#preview { background:#161a1f; border:1px solid #2f3742;
                             border-radius:6px; padding:8px; color:#9fd4ff;
                             font-family:Consolas; }
            QLabel#mode { color:#8b93a1; }
            QLabel#hint { color:#7d8796; }
            QLabel#stats { color:#7d8796; }
        """)
        self.readout.setObjectName("readout")
        self.preview.setObjectName("preview")
        self.mode_label.setObjectName("mode")
        hint.setObjectName("hint")
        self.stats_label.setObjectName("stats")

    @staticmethod
    def _spin(value: int) -> QSpinBox:
        box = QSpinBox()
        box.setRange(0, ADC_FULL_SCALE)
        box.setValue(value)
        return box

    def _build_worker(self) -> None:
        self.worker = SerialWorker()
        self.worker.frameReceived.connect(self.on_frame)
        self.worker.stateChanged.connect(self.on_state)
        self.worker.errorReport.connect(self.log_error)

        self.keepalive = QTimer(self)
        self.keepalive.setInterval(self.KEEPALIVE_MS)
        self.keepalive.timeout.connect(self._keepalive)

        self.rate_timer = QTimer(self)
        self.rate_timer.setInterval(1000)
        self.rate_timer.timeout.connect(self._update_rate)
        self.rate_timer.start()

        # 10 秒自动采集的进度刷新（不依赖串口帧，避免没有数据时进度条卡住）
        self.auto_timer = QTimer(self)
        self.auto_timer.setInterval(100)
        self.auto_timer.timeout.connect(self._auto_tick)

    # ---------------- 串口 ----------------
    def refresh_ports(self) -> None:
        self.port_box.clear()
        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        for port in ports:
            label = f"{port.device} · {port.description}" if port.description else port.device
            self.port_box.addItem(label, port.device)
        if not ports:
            self.port_box.addItem("未发现串口", "")
        self.log(f"发现 {len(ports)} 个串口")

    def toggle_connection(self) -> None:
        if self.connected:
            self.worker.stop()
            return

        port = self.port_box.currentData()
        if not port:
            QMessageBox.warning(self, "没有串口",
                                "没有发现可用串口，请插好 USB-485 转接器后点“刷新”。")
            return
        try:
            baud = int(self.baud_box.currentText())
        except ValueError:
            QMessageBox.warning(self, "波特率错误", "波特率必须是整数。")
            return
        self.log(f"打开 {port} @ {baud}")
        self.worker.start_port(port, baud)

    @Slot(bool, str)
    def on_state(self, connected: bool, message: str) -> None:
        self.connected = connected
        self.state_label.setText(message)
        self.state_label.setStyleSheet("color:#7ad18b;" if connected else "color:#8b93a1;")
        self.connect_btn.setText("关闭串口" if connected else "打开串口")

        self.enter_btn.setEnabled(connected)
        self.write_btn.setEnabled(connected)
        self.read_btn.setEnabled(connected)
        self.reset_btn.setEnabled(connected)

        if not connected:
            self._cancel_auto_calibration("串口已断开")
            self.config_mode = False
            self.keepalive.stop()
            self.exit_btn.setEnabled(False)
            self.enter_btn.setEnabled(False)
            self.scope.set_inactive()
            self._collect = None
        else:
            self.exit_btn.setEnabled(False)
            self.enter_btn.setEnabled(True)
        self._reset_mode_label()
        self.log(message)

    def send_cmd(self, fc: int, data: bytes = b"", quiet: bool = False) -> int:
        self.seq = (self.seq + 1) & 0xFF
        frame = build_frame(self.addr_spin.value(), fc, self.seq, data)
        self.worker.send(frame)
        self.tx_count += 1
        if not quiet:
            self.log(f"TX FC=0x{fc:02X} SEQ={self.seq:02X} | {hex_str(frame)}")
        self.update_stats()
        return self.seq

    # ---------------- 模式 ----------------
    def enter_config(self) -> None:
        if not self.connected:
            return
        if not self._warned_config:
            answer = QMessageBox.question(
                self, "进入配置模式",
                "进入配置模式后遥控器停止发送控制帧，AGV 会判定失联并停车。\n"
                "标定期间请确保设备处于安全状态。\n\n继续吗？",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.Yes)
            if answer != QMessageBox.StandardButton.Yes:
                return
            self._warned_config = True

        # 数据域 1 字节：上报周期，单位 10ms，10 = 100ms
        self.send_cmd(FC_ENTER_CFG, bytes([10]))
        self.config_mode = True
        self.keepalive.start()
        self.enter_btn.setEnabled(False)
        self.exit_btn.setEnabled(True)
        self.scope.clear_trail()
        self._reset_mode_label()
        self.log("已发送进入配置模式，等待应答 0x90")
        self._begin_auto_wait()

    def exit_config(self) -> None:
        self._cancel_auto_calibration("已退出配置模式")
        self.send_cmd(FC_EXIT_CFG)
        self.keepalive.stop()
        self.config_mode = False
        self.enter_btn.setEnabled(True)
        self.exit_btn.setEnabled(False)
        self.exit_btn.setEnabled(False)
        self.scope.set_inactive()
        self._reset_mode_label()
        self.log("已发送退出配置模式，等待应答 0x91")

    @Slot()
    def _keepalive(self) -> None:
        if self.connected and self.config_mode:
            self.send_cmd(FC_ENTER_CFG, bytes([10]), quiet=True)
            self.log("保活：重发 0x10，避免固件 60s 自动退出配置模式")

    # ---------------- 10 秒自动采集 ----------------
    def _begin_auto_wait(self) -> None:
        """已发 0x10：先等第一帧 0x02，收到后才开始 10 秒计时。

        这样 10 秒一定对应配置模式下的真实 ADC 数据；没进配置模式时
        会在 AUTO_WAIT_TIMEOUT 后给出明确失败原因，而不是傻等 10 秒。
        """
        self._cancel_auto_calibration()
        self._auto_pending = True
        self._enter_retry = 0
        self._auto_wait_start = time.monotonic()

        self.auto_progress.setRange(0, 0)          # 不确定进度：等待动画
        self.auto_progress.setFormat("等待配置上报…")
        self.auto_progress.setVisible(True)
        self.auto_timer.start()

        self.mode_label.setText("已发送进入配置模式，等待 0x90 / 第一帧 0x02…")
        self.log(f"等待首帧配置上报 0x02（最多 {self.AUTO_WAIT_TIMEOUT:.0f} 秒）")

    def _begin_auto_collection(self, frame: dict) -> None:
        """收到第一帧 0x02：以该帧为中位，开始 10 秒极值统计。"""
        self._auto_pending = False
        self._auto_active = True
        self._auto_start = time.monotonic()
        self._auto_samples = []
        self._auto_mid = None

        self.auto_progress.setRange(0, 100)
        self.auto_progress.setValue(0)
        self.auto_progress.setFormat("自动采集 %p%")

        if not self._enter_ack_ok:
            self.log("⚠ 未收到 0x90 应答，但已收到 0x02，按已进入配置模式处理")

        self._on_auto_frame(frame)                 # 第一帧即中位
        self.mode_label.setText(
            "自动采集：请先保持摇杆居中（第一帧记为中位），"
            "随后把摇杆推到 X/Y 各方向极限，持续 10 秒")
        self.log("收到首帧 0x02，开始 10 秒自动采集")

    def _fail_auto(self, message: str) -> None:
        self._auto_pending = False
        self._auto_active = False
        self.auto_timer.stop()
        self.auto_progress.setRange(0, 100)
        self.auto_progress.setValue(0)
        self.auto_progress.setFormat("自动采集失败")
        self.mode_label.setText("自动采集失败：" + message)
        self.log("自动采集失败：" + message)
        self.statusBar().showMessage("自动采集失败：" + message, 8000)

    def _cancel_auto_calibration(self, reason: str = "") -> None:
        was_active = self._auto_active or self._auto_pending
        self._auto_pending = False
        self._auto_active = False
        self._auto_samples = []
        self._auto_mid = None
        self._enter_ack_ok = False
        self._enter_retry = 0
        if hasattr(self, "auto_timer"):
            self.auto_timer.stop()
        if hasattr(self, "auto_progress"):
            self.auto_progress.setRange(0, 100)
            self.auto_progress.setValue(0)
            self.auto_progress.setVisible(False)
        if was_active and reason:
            self.log(f"自动采集已取消：{reason}")

    @Slot()
    def _auto_tick(self) -> None:
        if self._auto_pending:
            elapsed = time.monotonic() - self._auto_wait_start
            self.auto_progress.setFormat(f"等待配置上报 {elapsed:.1f}s")
            if elapsed >= self.AUTO_WAIT_TIMEOUT:
                if self._enter_ack_ok:
                    self._fail_auto(
                        "已收到 0x90，但 3 秒内没有收到 0x02；"
                        "请确认遥控器固件会在配置模式发送配置上报帧")
                elif self._enter_retry < self.ENTER_CFG_RETRIES:
                    # LoRa 上电同步会短暂占用串口，第一帧 0x10 可能正好丢掉
                    self._enter_retry += 1
                    self.log(f"未收到 0x90，重发进入配置指令 0x10"
                             f"（第 {self._enter_retry} 次）")
                    self.send_cmd(FC_ENTER_CFG, bytes([10]), quiet=True)
                    self._auto_wait_start = time.monotonic()
                    self.auto_progress.setFormat("等待配置上报…")
                else:
                    # 多次 0x90 都没收到：大概率没进配置模式，恢复界面
                    self.config_mode = False
                    self.keepalive.stop()
                    self.enter_btn.setEnabled(True)
                    self.exit_btn.setEnabled(False)
                    self._fail_auto(
                        f"重发 {self.ENTER_CFG_RETRIES} 次后仍未收到 0x90/0x02；"
                        f"请检查遥控器地址（当前 {self.addr_spin.value()}）、"
                        "串口连接，确认遥控器已进入配置模式")
            return

        if not self._auto_active:
            return

        elapsed = time.monotonic() - self._auto_start
        pct = min(100, int(elapsed * 100.0 / self.AUTO_CALIB_SECONDS))
        self.auto_progress.setValue(pct)
        self.mode_label.setText(
            f"自动采集中 {elapsed:4.1f}s / {self.AUTO_CALIB_SECONDS:.0f}s"
            f"（已收 {len(self._auto_samples)} 帧）：请把摇杆推到 X/Y 各方向极限")

        if elapsed >= self.AUTO_CALIB_SECONDS:
            self._finish_auto_calibration()

    def _on_auto_frame(self, frame: dict) -> None:
        """收到一帧 0x02：第一帧作为中位，其余帧全部参与极值统计。"""
        if self._auto_mid is None:
            self._auto_mid = (frame["x_f"], frame["y_f"])
            self.x_mid.setValue(frame["x_f"])
            self.y_mid.setValue(frame["y_f"])
            self._refresh_scope_marks()
            self.log(f"自动采集：中位已记录 X={frame['x_f']} Y={frame['y_f']}（第一帧）")

        self._auto_samples.append((frame["x_f"], frame["y_f"]))

    def _finish_auto_calibration(self) -> None:
        self._auto_pending = False
        self._auto_active = False
        self.auto_timer.stop()

        samples = self._auto_samples
        mid = self._auto_mid
        self._auto_samples = []
        self._auto_mid = None
        self.auto_progress.setValue(100)

        if not samples or mid is None:
            self._fail_auto("10 秒采集结束但没有有效 ADC 数据")
            return

        xs = [s[0] for s in samples]
        ys = [s[1] for s in samples]
        x_min, x_max = min(xs), max(xs)
        y_min, y_max = min(ys), max(ys)

        self.x_min.setValue(x_min)
        self.x_max.setValue(x_max)
        self.y_min.setValue(y_min)
        self.y_max.setValue(y_max)
        self.auto_progress.setFormat("自动采集完成")
        self._refresh_scope_marks()
        self.update_preview()
        self._reset_mode_label()
        self.log(f"自动采集完成：{len(samples)} 帧，中位 X={mid[0]} Y={mid[1]}；"
                 f"X {x_min}~{x_max}，Y {y_min}~{y_max}")

        if (mid[0] - x_min < CALIB_MIN_GAP or x_max - mid[0] < CALIB_MIN_GAP or
                mid[1] - y_min < CALIB_MIN_GAP or y_max - mid[1] < CALIB_MIN_GAP):
            self.log(f"⚠ 采集范围偏小：中位与最小/最大间距应大于 {CALIB_MIN_GAP}，"
                     f"请确认摇杆已推到各方向极限")

        self.statusBar().showMessage(
            "自动采集完成，已填入 X/Y 最小值和最大值", 6000)

    # ---------------- 采点 ----------------
    def record_point(self, kind: str, count: int) -> None:
        if not self.connected:
            QMessageBox.warning(self, "未连接", "请先打开串口。")
            return
        if not self.config_mode:
            QMessageBox.warning(self, "不在配置模式",
                                "标定点需要 ADC 原始值，请先点“进入配置模式”。")
            return
        if self._auto_pending or self._auto_active:
            QMessageBox.information(self, "自动采集进行中",
                                    "正在等待配置上报或自动采集 10 秒 ADC，"
                                    "请等进度条结束后再手动记录。")
            return

        self._collect_kind = kind
        self._collect = []
        self._collect_need = count
        self.log(f"开始采集 {kind}（{count} 帧，约 {count * 0.1:.1f}s）")

    def _finish_collect(self) -> None:
        kind = self._collect_kind
        samples = self._collect or []
        self._collect = None
        if not samples:
            return

        def trim_avg(values: list) -> int:
            values = sorted(values)
            if len(values) >= 5:                     # 去掉首尾各 10%，抗单帧毛刺
                cut = max(1, len(values) // 10)
                values = values[cut:-cut]
            return int(round(sum(values) / len(values)))

        mx = trim_avg([s[0] for s in samples])
        my = trim_avg([s[1] for s in samples])
        xs = [s[0] for s in samples]
        ys = [s[1] for s in samples]
        self.log(f"{kind} 完成：X={mx}({min(xs)}~{max(xs)})  Y={my}({min(ys)}~{max(ys)})")

        target = getattr(self, POINT_ATTR[kind])
        target.setValue(mx if kind.startswith("x") else my)
        self._refresh_scope_marks()
        self.update_preview()

    @Slot()
    def _refresh_scope_marks(self) -> None:
        self.scope.set_mid(self.x_mid.value(), self.y_mid.value())
        self.scope.set_limits((self.x_min.value(), self.x_max.value(),
                               self.y_min.value(), self.y_max.value()))
        self.scope.set_deadzone(self.deadzone.value())

    # ---------------- 指令 ----------------
    def write_calib(self) -> None:
        p = dict(xMin=self.x_min.value(), xMid=self.x_mid.value(), xMax=self.x_max.value(),
                 yMin=self.y_min.value(), yMid=self.y_mid.value(), yMax=self.y_max.value(),
                 deadzone=self.deadzone.value())
        if not self._params_ok(p):
            return
        data = struct.pack("<HHHHHHB", p["xMin"], p["xMid"], p["xMax"],
                           p["yMin"], p["yMid"], p["yMax"], p["deadzone"])
        self.send_cmd(FC_WRITE_CALIB, data)
        self.log("已发送写入标定，等待 0xA0 应答")

    def _params_ok(self, p: dict) -> bool:
        checks = [
            ("xMid", "xMin", "X 中位", "X 最小"),
            ("xMax", "xMid", "X 最大", "X 中位"),
            ("yMid", "yMin", "Y 中位", "Y 最小"),
            ("yMax", "yMid", "Y 最大", "Y 中位"),
        ]
        for hi, lo, hi_name, lo_name in checks:
            if p[hi] <= p[lo] + CALIB_MIN_GAP:
                QMessageBox.warning(
                    self, "参数不合法",
                    f"{hi_name}({p[hi]}) 必须比 {lo_name}({p[lo]}) 大 {CALIB_MIN_GAP} 以上。")
                return False
        return True

    def read_calib(self) -> None:
        self.send_cmd(FC_READ_CALIB)
        self.log("已发送读取标定，等待 0xB0 应答")

    def factory_reset(self) -> None:
        answer = QMessageBox.question(
            self, "恢复出厂设置",
            "会把遥控器里的标定参数重置为默认值（0 / 2048 / 4095，死区 3%）并写入 Flash。\n继续吗？",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No)
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.send_cmd(FC_FACTORY_RESET)
        self.log("已发送恢复出厂，等待 0xA1 应答")

    # ---------------- 收帧 ----------------
    @Slot(dict)
    def on_frame(self, frame: dict) -> None:
        self.rx_count += 1
        self._rate_frames += 1

        if frame["fc"] != FC_CFG_REPORT:
            self.log(f"RX FC=0x{frame['fc']:02X} SEQ={frame['seq']:02X} | {hex_str(frame['raw'])}")

        if frame["fc"] == FC_CTRL:
            self._show_ctrl(frame)
        elif frame["fc"] == FC_CFG_REPORT:
            self._show_report(frame)
        elif frame["fc"] in ACK_CODES:
            self._handle_ack(frame)
        self.update_stats()

    def _show_ctrl(self, frame: dict) -> None:
        # 配置模式下遥控器不应再发 0x01；如果收到，说明它已经退回正常模式
        if self._enter_ack_ok and (self._auto_pending or self._auto_active):
            self._cancel_auto_calibration("收到 0x01 控制帧，遥控器已退回正常模式")
            self.config_mode = False
            self.keepalive.stop()
            self.enter_btn.setEnabled(self.connected)
            self.exit_btn.setEnabled(False)
            self._reset_mode_label()
            self.log("⚠ 收到 0x01 控制帧：遥控器已退出配置模式，自动采集取消")

        self.readout.setText(
            f"<span style='color:#8b93a1'>控制帧 0x01</span><br>"
            f"X={frame['x']:+5d}　Y={frame['y']:+5d}　"
            f"KEY=0x{frame['key']:02X}　VBAT={frame['vbat']} mV")
        # 正常模式没有原始 ADC，按标定后的百分比反推一个大致位置
        self.scope.set_point(2048 + frame["x"] * 2048 // 1000,
                             2048 + frame["y"] * 2048 // 1000)

    def _show_report(self, frame: dict) -> None:
        key_bits = "".join("1" if frame["key"] & (1 << (4 - i)) else "0" for i in range(5))
        # 当前硬件是 6 位拨码：bit5~bit0 依次显示为 TW6~TW1
        dip_bits = "".join("1" if frame["dip"] & (1 << (5 - i)) else "0" for i in range(6))
        self.readout.setText(
            f"<span style='color:#8b93a1'>配置上报 0x02</span><br>"
            f"<b>原始 X {frame['x_raw']:4d}　Y {frame['y_raw']:4d}</b>　"
            f"滤波 {frame['x_f']:4d} / {frame['y_f']:4d}<br>"
            f"VBAT {frame['vbat']} mV ({frame['vbat'] / 1000:.2f} V)　"
            f"KEY 0x{frame['key']:02X} [{key_bits}]　DIP 0x{frame['dip']:02X} [{dip_bits}]　"
            f"{self.rate_hz:.0f} Hz")

        self.scope.set_point(frame["x_raw"], frame["y_raw"])

        if self._auto_pending:
            self._begin_auto_collection(frame)
        elif self._auto_active:
            self._on_auto_frame(frame)
        elif self._collect is not None:
            self._collect.append((frame["x_f"], frame["y_f"]))
            left = max(0, self._collect_need - len(self._collect))
            self.mode_label.setText(f"正在采集 {self._collect_kind} … 还需 {left} 帧")
            if left == 0:
                self._reset_mode_label()
                self._finish_collect()
        self.update_preview(last=(frame["x_f"], frame["y_f"]))

    def _handle_ack(self, frame: dict) -> None:
        fc = frame["fc"]
        status = frame.get("status", 0xFF)
        text = STATUS_TEXT.get(status, f"未知({status:02X})")

        if fc == 0x90:
            if status == 0x00:
                self._enter_ack_ok = True
                self.log("遥控器已进入配置模式（0x90 成功），等待首帧 0x02")
            else:
                self.log(f"进入配置模式被拒绝：{text}")
                self._cancel_auto_calibration("进入配置模式被拒绝")
                self.config_mode = False
                self.keepalive.stop()
                self.enter_btn.setEnabled(True)
                self.exit_btn.setEnabled(False)
                self._reset_mode_label()
        elif fc == 0x91:
            self.log("遥控器已退出配置模式（0x91 成功）" if status == 0x00 else f"退出失败：{text}")
        elif fc == 0xA0:
            if status == 0x00:
                self.log("✅ 标定参数已写入 Flash（0xA0 成功）")
                self.statusBar().showMessage("标定参数写入成功", 5000)
            else:
                self.log(f"❌ 写入标定失败：{text}")
                QMessageBox.warning(self, "写入失败", f"遥控器返回：{text}")
        elif fc == 0xA1:
            if status == 0x00:
                self.log("✅ 已恢复出厂设置（0xA1 成功）")
                for name, value in DEFAULT_CALIB.items():
                    getattr(self, POINT_ATTR[name]).setValue(value)
                self._refresh_scope_marks()
                self.update_preview()
                self.statusBar().showMessage("已恢复出厂", 5000)
            else:
                self.log(f"❌ 恢复出厂失败：{text}")
                QMessageBox.warning(self, "恢复出厂失败", f"遥控器返回：{text}")
        elif fc == 0xB0:
            if status == 0x00:
                for name in ("xMin", "xMid", "xMax", "yMin", "yMid", "yMax"):
                    getattr(self, POINT_ATTR[name]).setValue(frame[name])
                self.deadzone.setValue(frame["deadzone"])
                self._refresh_scope_marks()
                self.update_preview()
                state = "已标定（数据来自 Flash）" if frame["valid"] else "未标定（正在用默认值）"
                self.log(f"读取标定：X({frame['xMin']}/{frame['xMid']}/{frame['xMax']}) "
                         f"Y({frame['yMin']}/{frame['yMid']}/{frame['yMax']}) "
                         f"死区={frame['deadzone']}，{state}")
            else:
                self.log(f"读取标定失败：{text}")
        elif fc == 0x81:
            self.log(f"控制应答：{text}")

    # ---------------- 显示 ----------------
    def update_preview(self, last: Optional[tuple] = None) -> None:
        if last is not None:
            self._last_point = last
        if self._last_point is None:
            return

        xf, yf = self._last_point
        x_out = map_axis(int(xf), self.x_min.value(), self.x_mid.value(),
                         self.x_max.value(), self.deadzone.value())
        y_out = map_axis(int(yf), self.y_min.value(), self.y_mid.value(),
                         self.y_max.value(), self.deadzone.value())
        self.preview.setText(f"标定后输出　X={x_out:+5d}　Y={y_out:+5d}"
                             f"　(-1000~+1000，0.1% 单位)")

    @Slot()
    def _update_rate(self) -> None:
        self.rate_hz = float(self._rate_frames)
        self._rate_frames = 0

    @Slot()
    def update_stats(self) -> None:
        self.stats_label.setText(
            f"TX {self.tx_count} / RX {self.rx_count} 帧　"
            f"CRC 错 {self.worker.crcErrs}　长度错 {self.worker.lenErrs}")

    def _reset_mode_label(self) -> None:
        self.mode_label.setText(
            "当前：配置模式（遥控器在上报 ADC 原始值）" if self.config_mode
            else "当前：正常模式（遥控器在发控制帧）")

    def log(self, text: str) -> None:
        stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.log_view.appendPlainText(f"[{stamp}] {text}")

    @Slot(str)
    def log_error(self, text: str) -> None:
        self.log(f"⚠ {text}")

    def closeEvent(self, event) -> None:                # noqa: N802
        self._cancel_auto_calibration()
        self.keepalive.stop()
        self.worker.stop()
        super().closeEvent(event)


def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("JoystickCalibrate")
    window = MainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
