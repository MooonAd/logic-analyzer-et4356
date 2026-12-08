r"""
ET4356 16-Channel Logic Analyzer — Full-HD Desktop Application v1.8
Features:
  - Raw Mode (16,384 samples) + Native RLE Compression (8,192 records, zero 1 GiB blowup)
  - Timing Mode (up to 108 MS/s) + External Clock State Mode (CH15 rising edge)
  - Multi-Group Auto Identify (I2C, SPI, UART, PWM/Clock, Manchester) on background QThread
  - Channel Manager: Custom names, Show/Hide / Active-Only filter, Per-Channel Deskew (ns), config.json
  - Draggable A/B Cursors (with frame snap), Quick View Controls (Fit All / Zoom / Trigger / Cursor Snap)
  - Live Hover Time/Logic Readout, PNG Screenshot Export, Sigrok (.sr), VCD (.vcd), CSV (.csv), Session (.la16.npz)
Run: python d:\Documents\et4356\host\app.py
"""
from __future__ import annotations

import csv
import json
import os
import sys
import threading
from typing import Optional
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QPointF, QRectF, Qt, QThread, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QIcon, QKeySequence, QPainter, QPainterPath, QPen, QPixmap, QPolygonF, QShortcut
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMenu,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from auto_identify import IdentifiedSignal, auto_identify_capture
from decoders import (
    decode_i2c,
    decode_manchester,
    decode_parallel,
    decode_spi,
    decode_uart,
    detect_uart_baud,
    export_csv,
    export_sigrok_sr,
    export_vcd,
    load_session,
    save_session,
)
from metrics import measure_all_channels, measure_skew_table
from protocol import (
    CaptureResult,
    EDGE_ANY,
    EDGE_FALL,
    EDGE_NONE,
    EDGE_RISE,
    LogicAnalyzerClient,
    list_serial_ports,
)

DEFAULT_CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "la_config.json")
CAPTURES_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "captures"))

CHANNEL_COLORS = [
    "#38bdf8", "#34d399", "#fbbf24", "#f87171",
    "#a78bfa", "#fb923c", "#2dd4bf", "#f472b6",
    "#60a5fa", "#4ade80", "#facc15", "#ef4444",
    "#c084fc", "#fdba74", "#22d3ee", "#e879f9",
]


def fmt_freq(hz: Optional[float]) -> str:
    if hz is None:
        return "-"
    if hz >= 1e6:
        return f"{hz / 1e6:.4f} MHz"
    if hz >= 1e3:
        return f"{hz / 1e3:.3f} kHz"
    return f"{hz:.2f} Hz"


def fmt_time_ns(ns: Optional[float]) -> str:
    if ns is None:
        return "-"
    a = abs(ns)
    if a >= 1e6:
        return f"{ns / 1e6:.3f} ms"
    if a >= 1e3:
        return f"{ns / 1e3:.3f} us"
    return f"{ns:.2f} ns"


def fmt_span_us(us: float) -> str:
    a = abs(us)
    if a >= 1e6:
        return f"{us / 1e6:.3f} s"
    if a >= 1e3:
        return f"{us / 1e3:.2f} ms"
    return f"{us:.1f} us"


class CaptureWorker(QThread):
    finished_ok = Signal(object)
    failed = Signal(str)

    def __init__(self, client: LogicAnalyzerClient, kwargs: dict, cancel_event: threading.Event):
        super().__init__()
        self.client = client
        self.kwargs = kwargs
        self.cancel_event = cancel_event

    def run(self):
        try:
            res = self.client.capture_once(**self.kwargs, cancel_event=self.cancel_event)
            self.finished_ok.emit(res)
        except Exception as exc:
            self.failed.emit(str(exc))


class AutoIdentifyWorker(QThread):
    finished_ok = Signal(int, object)
    failed = Signal(int, str)

    def __init__(self, res: CaptureResult, ch_names: list[str], cap_gen: int):
        super().__init__()
        self.res = res
        self.ch_names = list(ch_names)
        self.cap_gen = cap_gen

    def run(self):
        try:
            findings = auto_identify_capture(self.res, channel_names=self.ch_names)
            self.finished_ok.emit(self.cap_gen, findings)
        except Exception as exc:
            self.failed.emit(self.cap_gen, str(exc))


def _make_icon(kind: str, color: str = "#e2e8f0", size: int = 14) -> QIcon:
    """Draw crisp vector icons with consistent stroke weight (zero emoji/unicode glyphs)."""
    pm = QPixmap(size, size)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing, True)
    pen = QPen(QColor(color), 1.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
    p.setPen(pen)
    s = float(size)
    if kind == "play":
        p.setBrush(QColor(color))
        p.setPen(Qt.NoPen)
        p.drawPolygon(QPolygonF([QPointF(s * 0.25, s * 0.16), QPointF(s * 0.85, s * 0.5), QPointF(s * 0.25, s * 0.84)]))
    elif kind == "stop":
        p.setBrush(QColor(color))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(QRectF(s * 0.22, s * 0.22, s * 0.56, s * 0.56), 2.0, 2.0)
    elif kind == "refresh":
        p.drawArc(QRectF(s * 0.18, s * 0.18, s * 0.64, s * 0.64), 35 * 16, 285 * 16)
        p.drawPolyline(QPolygonF([QPointF(s * 0.62, s * 0.16), QPointF(s * 0.84, s * 0.22), QPointF(s * 0.78, s * 0.44)]))
    elif kind == "scan":
        path = QPainterPath()
        path.moveTo(s * 0.10, s * 0.68)
        path.lineTo(s * 0.30, s * 0.68)
        path.lineTo(s * 0.30, s * 0.28)
        path.lineTo(s * 0.58, s * 0.28)
        path.lineTo(s * 0.58, s * 0.68)
        path.lineTo(s * 0.90, s * 0.68)
        p.drawPath(path)
        p.drawLine(QPointF(s * 0.78, s * 0.16), QPointF(s * 0.78, s * 0.42))
        p.drawLine(QPointF(s * 0.65, s * 0.29), QPointF(s * 0.91, s * 0.29))
    elif kind == "fit":
        p.drawPolyline(QPolygonF([QPointF(s * 0.15, s * 0.38), QPointF(s * 0.15, s * 0.15), QPointF(s * 0.38, s * 0.15)]))
        p.drawPolyline(QPolygonF([QPointF(s * 0.62, s * 0.15), QPointF(s * 0.85, s * 0.15), QPointF(s * 0.85, s * 0.38)]))
        p.drawPolyline(QPolygonF([QPointF(s * 0.15, s * 0.62), QPointF(s * 0.15, s * 0.85), QPointF(s * 0.38, s * 0.85)]))
        p.drawPolyline(QPolygonF([QPointF(s * 0.62, s * 0.85), QPointF(s * 0.85, s * 0.85), QPointF(s * 0.85, s * 0.62)]))
    elif kind == "zoom_in":
        p.drawLine(QPointF(s * 0.20, s * 0.50), QPointF(s * 0.80, s * 0.50))
        p.drawLine(QPointF(s * 0.50, s * 0.20), QPointF(s * 0.50, s * 0.80))
    elif kind == "zoom_out":
        p.drawLine(QPointF(s * 0.20, s * 0.50), QPointF(s * 0.80, s * 0.50))
    elif kind == "trig":
        p.drawPolyline(QPolygonF([QPointF(s * 0.14, s * 0.76), QPointF(s * 0.48, s * 0.76), QPointF(s * 0.48, s * 0.24), QPointF(s * 0.86, s * 0.24)]))
        p.drawPolyline(QPolygonF([QPointF(s * 0.34, s * 0.52), QPointF(s * 0.48, s * 0.36), QPointF(s * 0.62, s * 0.52)]))
    elif kind == "cursors":
        p.drawLine(QPointF(s * 0.20, s * 0.18), QPointF(s * 0.20, s * 0.82))
        p.drawLine(QPointF(s * 0.80, s * 0.18), QPointF(s * 0.80, s * 0.82))
        p.drawLine(QPointF(s * 0.30, s * 0.50), QPointF(s * 0.70, s * 0.50))
    elif kind == "export":
        p.drawPolyline(QPolygonF([QPointF(s * 0.20, s * 0.62), QPointF(s * 0.20, s * 0.82), QPointF(s * 0.80, s * 0.82), QPointF(s * 0.80, s * 0.62)]))
        p.drawLine(QPointF(s * 0.50, s * 0.64), QPointF(s * 0.50, s * 0.18))
        p.drawPolyline(QPolygonF([QPointF(s * 0.32, s * 0.36), QPointF(s * 0.50, s * 0.18), QPointF(s * 0.68, s * 0.36)]))
    elif kind == "session":
        path = QPainterPath()
        path.moveTo(s * 0.14, s * 0.30)
        path.lineTo(s * 0.14, s * 0.80)
        path.lineTo(s * 0.86, s * 0.80)
        path.lineTo(s * 0.86, s * 0.36)
        path.lineTo(s * 0.50, s * 0.36)
        path.lineTo(s * 0.42, s * 0.22)
        path.lineTo(s * 0.14, s * 0.22)
        path.closeSubpath()
        p.drawPath(path)
    p.end()
    return QIcon(pm)


class ColoredChannelAxis(pg.AxisItem):
    """Left waveform axis rendering each channel name in its assigned trace color."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.tick_colors: dict[str, QColor] = {}

    def set_tick_colors(self, mapping: dict[str, QColor]) -> None:
        self.tick_colors = dict(mapping)
        self.picture = None
        self.update()

    def drawPicture(self, p, axisSpec, tickSpecs, textSpecs):
        p.setRenderHint(p.RenderHint.Antialiasing, False)
        p.setRenderHint(p.RenderHint.TextAntialiasing, True)
        pen, p1, p2 = axisSpec
        p.setPen(pen)
        p.drawLine(p1, p2)
        for tpen, tp1, tp2 in tickSpecs:
            p.setPen(tpen)
            p.drawLine(tp1, tp2)
        if self.style["tickFont"] is not None:
            p.setFont(self.style["tickFont"])
        default_pen = self.textPen()
        bounding = self.boundingRect().toAlignedRect()
        p.setClipRect(bounding)
        for rect, flags, text in textSpecs:
            col = self.tick_colors.get(text)
            p.setPen(QPen(col) if col is not None else default_pen)
            p.drawText(rect, int(flags), text)


def _style_readonly_table(tbl: QTableWidget) -> None:
    tbl.setEditTriggers(QAbstractItemView.NoEditTriggers)
    tbl.setSelectionBehavior(QAbstractItemView.SelectRows)
    tbl.setSelectionMode(QAbstractItemView.SingleSelection)
    tbl.setAlternatingRowColors(True)
    tbl.verticalHeader().setVisible(False)
    tbl.verticalHeader().setDefaultSectionSize(28)
    tbl.setShowGrid(True)


def _vsep() -> QFrame:
    sep = QFrame()
    sep.setFrameShape(QFrame.VLine)
    sep.setStyleSheet("color: #243247; background: #243247; max-width: 1px; margin: 2px 4px;")
    return sep


class LogicAnalyzerWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.base_clk_mhz = 108
        self.setWindowTitle("ET4356 — 16-Channel Logic Analyzer v1.8 (108 MS/s · Raw + RLE · ExtClk · Auto Identify)")
        self.resize(1500, 900)
        self.setMinimumSize(1120, 680)

        self.client: Optional[LogicAnalyzerClient] = None
        self.worker: Optional[CaptureWorker] = None
        self._cancel_event: Optional[threading.Event] = None
        self.ai_worker: Optional[AutoIdentifyWorker] = None
        self._cap_gen: int = 0
        self.last_capture: Optional[CaptureResult] = None
        self.overlay_items: list = []
        self.lane_guides: list = []
        self.lane_bands: list = []
        self.decoded_spans: list[tuple[float, float]] = []
        self._active_only: bool = False
        self._last_edge_counts: list[int] = [0] * 16
        self._full_x_range: Optional[tuple[float, float]] = None

        # Per-channel user settings
        self.ch_names: list[str] = [f"CH{i}" for i in range(16)]
        self.ch_visible: list[bool] = [True] * 16
        self.ch_deskew_ns: list[float] = [0.0] * 16
        self.ch_row_map: dict[int, int] = {i: 15 - i for i in range(16)}

        self._apply_dark_theme()
        self._build_ui()
        self._setup_shortcuts()
        self._refresh_ports()
        self._populate_rates(108)
        self._load_config_silent(DEFAULT_CONFIG_PATH)

        self.auto_timer = QTimer(self)
        self.auto_timer.setInterval(250)
        self.auto_timer.timeout.connect(self._auto_tick)

    def _apply_dark_theme(self):
        pg.setConfigOptions(antialias=False, background="#090d14", foreground="#e2e8f0")
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background-color: #090d14;
                color: #f1f5f9;
                font-family: 'Segoe UI', sans-serif;
                font-size: 12px;
            }
            QFrame#toolbarCard {
                background-color: #111827;
                border: 1px solid #243247;
                border-radius: 8px;
            }
            QFrame#emptyOverlay {
                background-color: rgba(17, 24, 39, 232);
                border: 1px solid #2a3a52;
                border-radius: 10px;
            }
            QLabel#sectionTag {
                color: #94a3b8;
                font-weight: 600;
                font-size: 11px;
            }
            QLabel#winEstBadge {
                color: #cbd5e1;
                background-color: #0f172a;
                border: 1px solid #243247;
                border-radius: 5px;
                padding: 3px 8px;
                font-size: 11px;
            }
            QLabel#connBadgeOff {
                color: #fca5a5;
                background-color: #2a1419;
                border: 1px solid #6b2532;
                border-radius: 10px;
                padding: 3px 10px;
                font-weight: 700;
                font-size: 11px;
            }
            QLabel#connBadgeOn {
                color: #4ade80;
                background-color: #0f291e;
                border: 1px solid #1e6240;
                border-radius: 10px;
                padding: 3px 10px;
                font-weight: 700;
                font-size: 11px;
            }
            QLabel#connBadgeBusy {
                color: #fde047;
                background-color: #2b210d;
                border: 1px solid #785513;
                border-radius: 10px;
                padding: 3px 10px;
                font-weight: 700;
                font-size: 11px;
            }
            QPushButton {
                background-color: #1a2436;
                color: #f1f5f9;
                border: 1px solid #2e3e57;
                border-radius: 5px;
                padding: 4px 10px;
                min-height: 22px;
                font-weight: 500;
            }
            QPushButton:hover {
                background-color: #24324a;
                border-color: #4b6388;
            }
            QPushButton:focus {
                border: 1px solid #38bdf8;
                outline: none;
            }
            QPushButton:pressed {
                background-color: #141c2b;
            }
            QPushButton:disabled {
                color: #64748b;
                background-color: #101723;
                border-color: #1c2738;
            }
            QPushButton:checked {
                background-color: #1e40af;
                border-color: #3b82f6;
                color: #ffffff;
                font-weight: 600;
            }
            QPushButton#primaryBtn {
                background-color: #16a34a;
                border-color: #22c55e;
                color: #ffffff;
                font-weight: 700;
                padding: 4px 14px;
            }
            QPushButton#primaryBtn:hover {
                background-color: #22c55e;
                border-color: #4ade80;
            }
            QPushButton#primaryBtn:focus {
                border-color: #86efac;
            }
            QPushButton#primaryBtn:disabled {
                background-color: #143624;
                border-color: #1f4f36;
                color: #86efac;
            }
            QPushButton#dangerBtn {
                background-color: #7f1d1d;
                border-color: #b91c1c;
                color: #fee2e2;
                font-weight: 600;
                padding: 4px 10px;
            }
            QPushButton#dangerBtn:hover {
                background-color: #b91c1c;
                border-color: #ef4444;
                color: #ffffff;
            }
            QPushButton#dangerBtn:disabled {
                background-color: #151b26;
                border-color: #212c3d;
                color: #64748b;
            }
            QPushButton#accentBtn {
                background-color: #172554;
                border-color: #2563eb;
                color: #93c5fd;
                font-weight: 600;
                padding: 4px 12px;
            }
            QPushButton#accentBtn:hover {
                background-color: #1e3a8a;
                border-color: #38bdf8;
                color: #e0f2fe;
            }
            QPushButton#accentBtn:focus {
                border-color: #38bdf8;
            }
            QPushButton#accentBtn:disabled {
                background-color: #131c31;
                border-color: #1f2d47;
                color: #64748b;
            }
            QPushButton#miniBtn {
                padding: 3px 8px;
                font-size: 11px;
                min-height: 20px;
            }
            QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {
                background-color: #0b111c;
                color: #f1f5f9;
                border: 1px solid #2b3a52;
                border-radius: 5px;
                padding: 3px 7px;
                min-height: 22px;
            }
            QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover, QLineEdit:hover {
                border-color: #4b6388;
            }
            QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QLineEdit:focus {
                border-color: #38bdf8;
            }
            QComboBox QAbstractItemView {
                background-color: #111827;
                color: #f1f5f9;
                selection-background-color: #1d4ed8;
                border: 1px solid #2e3e57;
            }
            QCheckBox {
                spacing: 6px;
                color: #e2e8f0;
            }
            QCheckBox::indicator {
                width: 15px;
                height: 15px;
                border-radius: 3px;
                border: 1px solid #475569;
                background-color: #0b111c;
            }
            QCheckBox::indicator:hover {
                border-color: #38bdf8;
            }
            QCheckBox::indicator:checked {
                background-color: #2563eb;
                border-color: #60a5fa;
            }
            QTableWidget {
                background-color: #0c121e;
                alternate-background-color: #111928;
                gridline-color: #1e293b;
                border: 1px solid #243247;
                border-radius: 6px;
                selection-background-color: #1e3a8a;
                selection-color: #ffffff;
            }
            QTableWidget:focus {
                border-color: #38bdf8;
            }
            QHeaderView::section {
                background-color: #151f32;
                color: #cbd5e1;
                padding: 5px 7px;
                border: none;
                border-right: 1px solid #243247;
                border-bottom: 1px solid #334155;
                font-weight: 600;
                font-size: 11px;
            }
            QTabWidget::pane {
                border: 1px solid #243247;
                background-color: #0c121e;
                border-radius: 6px;
                top: -1px;
            }
            QTabBar::tab {
                background-color: #111827;
                color: #94a3b8;
                padding: 7px 14px;
                margin-right: 3px;
                border: 1px solid #243247;
                border-bottom: none;
                border-top-left-radius: 6px;
                border-top-right-radius: 6px;
                font-weight: 500;
            }
            QTabBar::tab:hover {
                background-color: #182338;
                color: #f1f5f9;
            }
            QTabBar::tab:selected {
                background-color: #1a2740;
                color: #38bdf8;
                font-weight: 700;
                border-color: #334a6e;
            }
            QSplitter::handle {
                background-color: #1e293b;
                height: 5px;
                border-radius: 2px;
            }
            QSplitter::handle:hover {
                background-color: #38bdf8;
            }
            QMenu {
                background-color: #111827;
                border: 1px solid #2e3e57;
                padding: 4px;
            }
            QMenu::item {
                padding: 6px 18px;
                border-radius: 4px;
            }
            QMenu::item:selected {
                background-color: #1d4ed8;
            }
            QStatusBar {
                background-color: #0c121e;
                border-top: 1px solid #243247;
                color: #cbd5e1;
                font-size: 11px;
            }
            QScrollBar:vertical, QScrollBar:horizontal {
                background: #0c121e;
                width: 10px;
                height: 10px;
                border: none;
            }
            QScrollBar::handle:vertical, QScrollBar::handle:horizontal {
                background: #334155;
                border-radius: 4px;
                min-height: 24px;
                min-width: 24px;
            }
            QScrollBar::handle:hover {
                background: #475569;
            }
            QScrollBar::add-line, QScrollBar::sub-line {
                height: 0px;
                width: 0px;
            }
        """)

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 4)
        root.setSpacing(6)

        # --- Top Control Card (3 compact, zero-clip rows) ---
        top_card = QFrame()
        top_card.setObjectName("toolbarCard")
        top_lay = QVBoxLayout(top_card)
        top_lay.setContentsMargins(10, 7, 10, 7)
        top_lay.setSpacing(6)

        # Row 1: Connection, Capture Actions & Export/Session
        bar1 = QHBoxLayout()
        bar1.setSpacing(6)

        self.lbl_conn_badge = QLabel("OFFLINE")
        self.lbl_conn_badge.setObjectName("connBadgeOff")
        bar1.addWidget(self.lbl_conn_badge)

        self.cb_port = QComboBox()
        self.cb_port.setMinimumWidth(175)
        self.cb_port.setMaximumWidth(270)
        self.cb_port.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        bar1.addWidget(self.cb_port)

        self.btn_refresh = QPushButton("")
        self.btn_refresh.setIcon(_make_icon("refresh", "#cbd5e1", 14))
        self.btn_refresh.setToolTip("Refresh serial COM ports")
        self.btn_refresh.setFixedWidth(30)
        self.btn_refresh.setCursor(Qt.PointingHandCursor)
        self.btn_refresh.clicked.connect(self._refresh_ports)
        bar1.addWidget(self.btn_refresh)

        self.btn_connect = QPushButton("Connect")
        self.btn_connect.setCursor(Qt.PointingHandCursor)
        self.btn_connect.clicked.connect(self._toggle_connect)
        bar1.addWidget(self.btn_connect)

        bar1.addWidget(_vsep())

        self.btn_capture = QPushButton(" Capture")
        self.btn_capture.setObjectName("primaryBtn")
        self.btn_capture.setIcon(_make_icon("play", "#ffffff", 13))
        self.btn_capture.setToolTip("Arm & capture from Tang Nano 9K (Shortcut: Space)")
        self.btn_capture.setCursor(Qt.PointingHandCursor)
        self.btn_capture.clicked.connect(self._start_capture)
        bar1.addWidget(self.btn_capture)

        self.btn_abort = QPushButton(" Stop")
        self.btn_abort.setObjectName("dangerBtn")
        self.btn_abort.setIcon(_make_icon("stop", "#fee2e2", 12))
        self.btn_abort.setToolTip("Abort armed/waiting capture")
        self.btn_abort.setEnabled(False)
        self.btn_abort.setVisible(False)
        self.btn_abort.setCursor(Qt.PointingHandCursor)
        self.btn_abort.clicked.connect(self._stop_capture)
        bar1.addWidget(self.btn_abort)

        self.btn_auto_id = QPushButton(" Auto Identify")
        self.btn_auto_id.setObjectName("accentBtn")
        self.btn_auto_id.setIcon(_make_icon("scan", "#93c5fd", 14))
        self.btn_auto_id.setToolTip(
            "Automatically identify I2C, SPI, UART, PWM/Clock, and Manchester across all 16 channels (Shortcut: Ctrl+I)"
        )
        self.btn_auto_id.setCursor(Qt.PointingHandCursor)
        self.btn_auto_id.clicked.connect(self._run_auto_identify)
        bar1.addWidget(self.btn_auto_id)

        self.chk_auto = QCheckBox("Loop")
        self.chk_auto.setToolTip("Continuous loop capture every 250 ms (re-arms automatically after each capture)")
        self.chk_auto.setCursor(Qt.PointingHandCursor)
        self.chk_auto.toggled.connect(self._toggle_auto)
        bar1.addWidget(self.chk_auto)

        bar1.addStretch()

        self.btn_export = QPushButton(" Export")
        self.btn_export.setIcon(_make_icon("export", "#cbd5e1", 13))
        self.btn_export.setCursor(Qt.PointingHandCursor)
        exp_menu = QMenu(self)
        exp_menu.addAction("Sigrok / PulseView (.sr)", self._export_sr)
        exp_menu.addAction("IEEE 1364 VCD (.vcd)", self._export_vcd)
        exp_menu.addAction("Transition CSV (.csv)", self._export_csv)
        exp_menu.addSeparator()
        exp_menu.addAction("Waveform Screenshot (.png)", self._export_png)
        self.btn_export.setMenu(exp_menu)
        bar1.addWidget(self.btn_export)

        self.btn_session = QPushButton(" Session")
        self.btn_session.setIcon(_make_icon("session", "#cbd5e1", 13))
        self.btn_session.setCursor(Qt.PointingHandCursor)
        ses_menu = QMenu(self)
        ses_menu.addAction("Save Session (.la16.npz)   Ctrl+S", self._save_session)
        ses_menu.addAction("Load Session (.la16.npz)   Ctrl+O", self._load_session)
        self.btn_session.setMenu(ses_menu)
        bar1.addWidget(self.btn_session)
        top_lay.addLayout(bar1)

        # Row 2: Sampling, Trigger & Quick Waveform View Controls
        bar2 = QHBoxLayout()
        bar2.setSpacing(6)

        lbl_r = QLabel("Rate:")
        lbl_r.setObjectName("sectionTag")
        bar2.addWidget(lbl_r)
        self.cb_rate = QComboBox()
        self.cb_rate.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        self.cb_rate.currentIndexChanged.connect(self._update_window_estimate)
        bar2.addWidget(self.cb_rate)

        self.chk_rle = QCheckBox("RLE")
        self.chk_rle.setToolTip(
            "Native FPGA Run-Length Compression (up to 8,192 records x 65,535 ticks).\n"
            "Recommended for long windows (hundreds of ms) at full base-clock edge resolution."
        )
        self.chk_rle.setCursor(Qt.PointingHandCursor)
        self.chk_rle.toggled.connect(self._on_rle_toggled)
        bar2.addWidget(self.chk_rle)

        self.chk_ext_clk = QCheckBox("ExtClk")
        self.chk_ext_clk.setToolTip("State Analyzer Mode: sample CH0..CH14 on every rising edge of CH15")
        self.chk_ext_clk.setCursor(Qt.PointingHandCursor)
        self.chk_ext_clk.toggled.connect(self._on_ext_clk_toggled)
        bar2.addWidget(self.chk_ext_clk)

        lbl_d = QLabel("Depth:")
        lbl_d.setObjectName("sectionTag")
        bar2.addWidget(lbl_d)
        self.cb_depth = QComboBox()
        self.cb_depth.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        self._populate_depths(False)
        self.cb_depth.currentIndexChanged.connect(self._update_window_estimate)
        bar2.addWidget(self.cb_depth)

        lbl_p = QLabel("Pre:")
        lbl_p.setObjectName("sectionTag")
        bar2.addWidget(lbl_p)
        self.cb_pre = QComboBox()
        self.cb_pre.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        for pct in (0, 10, 25, 50, 75, 90):
            self.cb_pre.addItem(f"{pct}%", pct)
        self.cb_pre.setCurrentText("10%")
        bar2.addWidget(self.cb_pre)

        bar2.addWidget(_vsep())

        lbl_t = QLabel("Trig:")
        lbl_t.setObjectName("sectionTag")
        bar2.addWidget(lbl_t)
        self.cb_trig_mode = QComboBox()
        self.cb_trig_mode.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        self.cb_trig_mode.addItems(["Force (Auto)", "Rising Edge", "Falling Edge", "Any Edge", "Pattern Only"])
        self.cb_trig_mode.setCurrentIndex(1)
        self.cb_trig_mode.setToolTip(
            "Force (Auto): capture immediately.\n"
            "Pattern Only + Mask 0000: wait for manual physical button S2 (Pin 3) on Tang Nano 9K."
        )
        self.cb_trig_mode.currentIndexChanged.connect(self._on_trig_mode_changed)
        bar2.addWidget(self.cb_trig_mode)

        self.cb_trig_ch = QComboBox()
        self.cb_trig_ch.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        for i in range(16):
            self.cb_trig_ch.addItem(f"CH{i}", i)
        bar2.addWidget(self.cb_trig_ch)

        lbl_m = QLabel("Mask:")
        lbl_m.setObjectName("sectionTag")
        bar2.addWidget(lbl_m)
        self.ed_mask = QLineEdit("0000")
        self.ed_mask.setFixedWidth(48)
        self.ed_mask.setFont(QFont("Consolas", 10))
        self.ed_mask.setToolTip("16-bit hex trigger pattern mask (e.g. 000F matches CH3..CH0)")
        bar2.addWidget(self.ed_mask)

        lbl_v = QLabel("Val:")
        lbl_v.setObjectName("sectionTag")
        bar2.addWidget(lbl_v)
        self.ed_val = QLineEdit("0000")
        self.ed_val.setFixedWidth(48)
        self.ed_val.setFont(QFont("Consolas", 10))
        self.ed_val.setToolTip("16-bit hex trigger pattern value")
        bar2.addWidget(self.ed_val)

        bar2.addStretch()

        # Quick Waveform View Controls
        self.btn_fit = QPushButton(" Fit All")
        self.btn_fit.setObjectName("miniBtn")
        self.btn_fit.setIcon(_make_icon("fit", "#cbd5e1", 12))
        self.btn_fit.setToolTip("Reset horizontal zoom to entire capture span (Shortcut: F)")
        self.btn_fit.setCursor(Qt.PointingHandCursor)
        self.btn_fit.clicked.connect(self._fit_all_view)
        bar2.addWidget(self.btn_fit)

        self.btn_zoom_in = QPushButton("")
        self.btn_zoom_in.setObjectName("miniBtn")
        self.btn_zoom_in.setIcon(_make_icon("zoom_in", "#cbd5e1", 12))
        self.btn_zoom_in.setFixedWidth(28)
        self.btn_zoom_in.setToolTip("Zoom in horizontally (2x)")
        self.btn_zoom_in.setCursor(Qt.PointingHandCursor)
        self.btn_zoom_in.clicked.connect(lambda: self._zoom_x(0.5))
        bar2.addWidget(self.btn_zoom_in)

        self.btn_zoom_out = QPushButton("")
        self.btn_zoom_out.setObjectName("miniBtn")
        self.btn_zoom_out.setIcon(_make_icon("zoom_out", "#cbd5e1", 12))
        self.btn_zoom_out.setFixedWidth(28)
        self.btn_zoom_out.setToolTip("Zoom out horizontally (2x)")
        self.btn_zoom_out.setCursor(Qt.PointingHandCursor)
        self.btn_zoom_out.clicked.connect(lambda: self._zoom_x(2.0))
        bar2.addWidget(self.btn_zoom_out)

        self.btn_go_trig = QPushButton(" Trig")
        self.btn_go_trig.setObjectName("miniBtn")
        self.btn_go_trig.setIcon(_make_icon("trig", "#fde047", 12))
        self.btn_go_trig.setToolTip("Center view on Trigger T=0 (Shortcut: T)")
        self.btn_go_trig.setCursor(Qt.PointingHandCursor)
        self.btn_go_trig.clicked.connect(self._jump_to_trigger)
        bar2.addWidget(self.btn_go_trig)

        self.btn_fit_ab = QPushButton(" A-B")
        self.btn_fit_ab.setObjectName("miniBtn")
        self.btn_fit_ab.setIcon(_make_icon("cursors", "#38bdf8", 12))
        self.btn_fit_ab.setToolTip("Zoom horizontally to A-B cursor span")
        self.btn_fit_ab.setCursor(Qt.PointingHandCursor)
        self.btn_fit_ab.clicked.connect(self._zoom_to_cursors)
        bar2.addWidget(self.btn_fit_ab)

        self.btn_active_only = QPushButton("Active CH")
        self.btn_active_only.setObjectName("miniBtn")
        self.btn_active_only.setCheckable(True)
        self.btn_active_only.setToolTip("Hide flat/idle channels (0 edges) and display only toggling channels")
        self.btn_active_only.setCursor(Qt.PointingHandCursor)
        self.btn_active_only.toggled.connect(self._toggle_active_only)
        bar2.addWidget(self.btn_active_only)
        top_lay.addLayout(bar2)

        # Row 3: Telemetry Strip (Window Estimate, Cursor Delta, Last Capture Info)
        bar3 = QHBoxLayout()
        bar3.setSpacing(8)

        self.lbl_win_est = QLabel("Window: 182.0 us")
        self.lbl_win_est.setObjectName("winEstBadge")
        self.lbl_win_est.setFont(QFont("Consolas", 10))
        self.lbl_win_est.setToolTip("Estimated capture span from current Rate, Depth, and RLE settings")
        bar3.addWidget(self.lbl_win_est)

        self.lbl_cursor = QLabel("A = 0.000 us  |  B = 10.000 us  |  dT = 10.000 us (100.000 kHz)")
        self.lbl_cursor.setFont(QFont("Consolas", 10))
        self.lbl_cursor.setStyleSheet(
            "color: #7dd3fc; padding: 3px 9px; background: #0b111c; "
            "border: 1px solid #1e2d45; border-radius: 5px;"
        )
        bar3.addWidget(self.lbl_cursor)

        bar3.addStretch()

        self.lbl_cap_info = QLabel("No capture yet — Connect or Load Session")
        self.lbl_cap_info.setFont(QFont("Consolas", 10))
        self.lbl_cap_info.setStyleSheet(
            "color: #cbd5e1; padding: 3px 9px; background: #0b111c; "
            "border: 1px solid #1e2d45; border-radius: 5px;"
        )
        bar3.addWidget(self.lbl_cap_info)
        top_lay.addLayout(bar3)
        root.addWidget(top_card)

        # --- Main Splitter (Balanced 58% Waveform / 42% Inspector) ---
        self.splitter = QSplitter(Qt.Vertical)
        self.splitter.setHandleWidth(6)
        root.addWidget(self.splitter, 1)

        # Waveform Plot + Empty-State Overlay
        plot_host = QWidget()
        plot_grid = QGridLayout(plot_host)
        plot_grid.setContentsMargins(0, 0, 0, 0)
        plot_grid.setSpacing(0)

        self.left_axis = ColoredChannelAxis(orientation="left")
        self.plot = pg.PlotWidget(axisItems={"left": self.left_axis})
        self.plot.showGrid(x=True, y=False, alpha=0.18)
        self.plot.setLabel("bottom", "Time relative to Trigger (us)")
        self.plot.setMouseEnabled(x=True, y=False)
        self.plot.getAxis("left").setWidth(96)
        self.plot.getAxis("left").setStyle(tickFont=QFont("Consolas", 9, QFont.Bold))
        self.plot.getAxis("bottom").setStyle(tickFont=QFont("Consolas", 9))

        self.curves = []
        for i in range(16):
            c = self.plot.plot([], [], pen=pg.mkPen(color=CHANNEL_COLORS[i], width=1.8))
            self.curves.append(c)

        self.cursor_region = pg.LinearRegionItem(
            values=(0.0, 10.0),
            orientation="vertical",
            movable=False,
            brush=QColor(56, 189, 248, 16),
            pen=pg.mkPen(None),
        )
        self.cursor_region.setZValue(-15)
        self.plot.addItem(self.cursor_region)

        self.trig_line = pg.InfiniteLine(
            pos=0.0, angle=90,
            pen=pg.mkPen("#facc15", width=1.4, style=Qt.DashLine),
            label="TRIG",
            labelOpts={"position": 0.98, "color": "#facc15", "fill": (17, 24, 39, 220)},
        )
        self.plot.addItem(self.trig_line)

        self.cursor_a = pg.InfiniteLine(
            pos=0.0, angle=90, movable=True,
            pen=pg.mkPen("#22d3ee", width=1.4),
            label="A",
            labelOpts={"position": 0.90, "color": "#22d3ee", "fill": (12, 24, 36, 220)},
        )
        self.cursor_b = pg.InfiniteLine(
            pos=10.0, angle=90, movable=True,
            pen=pg.mkPen("#e879f9", width=1.4),
            label="B",
            labelOpts={"position": 0.82, "color": "#e879f9", "fill": (28, 14, 36, 220)},
        )
        self.cursor_a.sigPositionChanged.connect(self._update_cursors)
        self.cursor_b.sigPositionChanged.connect(self._update_cursors)
        self.plot.addItem(self.cursor_a)
        self.plot.addItem(self.cursor_b)

        self._hover_proxy = pg.SignalProxy(
            self.plot.scene().sigMouseMoved, rateLimit=30, slot=self._on_plot_mouse_moved
        )

        plot_grid.addWidget(self.plot, 0, 0)

        self.empty_overlay = QFrame()
        self.empty_overlay.setObjectName("emptyOverlay")
        self.empty_overlay.setMaximumWidth(460)
        ov_lay = QVBoxLayout(self.empty_overlay)
        ov_lay.setContentsMargins(24, 20, 24, 20)
        ov_lay.setSpacing(10)
        ov_title = QLabel("Ready to Capture 16-Channel Waveforms")
        ov_title.setStyleSheet("font-size: 15px; font-weight: 700; color: #f8fafc; background: transparent;")
        ov_title.setAlignment(Qt.AlignCenter)
        ov_lay.addWidget(ov_title)
        ov_sub = QLabel(
            "Connect Tang Nano 9K on COM port and press Capture (Space), "
            "or open a saved .la16.npz session (Ctrl+O) to inspect and decode offline."
        )
        ov_sub.setWordWrap(True)
        ov_sub.setStyleSheet("color: #94a3b8; font-size: 12px; background: transparent;")
        ov_sub.setAlignment(Qt.AlignCenter)
        ov_lay.addWidget(ov_sub)
        ov_btns = QHBoxLayout()
        ov_btns.setSpacing(10)
        ov_btns.addStretch()
        btn_ov_load = QPushButton(" Load Session...")
        btn_ov_load.setIcon(_make_icon("session", "#cbd5e1", 13))
        btn_ov_load.setCursor(Qt.PointingHandCursor)
        btn_ov_load.clicked.connect(self._load_session)
        ov_btns.addWidget(btn_ov_load)
        btn_ov_demo = QPushButton(" Open ESP32 Demo")
        btn_ov_demo.setObjectName("accentBtn")
        btn_ov_demo.setIcon(_make_icon("scan", "#93c5fd", 13))
        btn_ov_demo.setCursor(Qt.PointingHandCursor)
        btn_ov_demo.clicked.connect(self._load_demo_session)
        ov_btns.addWidget(btn_ov_demo)
        ov_btns.addStretch()
        ov_lay.addLayout(ov_btns)
        plot_grid.addWidget(self.empty_overlay, 0, 0, Qt.AlignCenter)

        self.splitter.addWidget(plot_host)

        # Bottom Inspector Tabs
        self.tabs = QTabWidget()
        self.splitter.addWidget(self.tabs)
        self.splitter.setStretchFactor(0, 3)
        self.splitter.setStretchFactor(1, 2)
        self.splitter.setSizes([470, 320])

        # Tab 1: Auto Identify (Smart Detect)
        ai_tab = QWidget()
        ai_lay = QVBoxLayout(ai_tab)
        ai_lay.setContentsMargins(8, 8, 8, 6)
        ai_lay.setSpacing(6)
        ai_ctrl = QHBoxLayout()
        ai_ctrl.setSpacing(6)
        self.btn_ai_run = QPushButton(" Scan All 16 CH")
        self.btn_ai_run.setObjectName("accentBtn")
        self.btn_ai_run.setIcon(_make_icon("scan", "#93c5fd", 13))
        self.btn_ai_run.setCursor(Qt.PointingHandCursor)
        self.btn_ai_run.clicked.connect(self._run_auto_identify)
        ai_ctrl.addWidget(self.btn_ai_run)

        self.btn_ai_apply = QPushButton("Apply Selected to Decoder")
        self.btn_ai_apply.setObjectName("primaryBtn")
        self.btn_ai_apply.setCursor(Qt.PointingHandCursor)
        self.btn_ai_apply.clicked.connect(self._apply_selected_auto_id)
        ai_ctrl.addWidget(self.btn_ai_apply)

        self.btn_ai_rle = QPushButton("Recapture Longer (RLE 8192)")
        self.btn_ai_rle.setToolTip("Switch to RLE 8192 records + Force trigger for a much longer capture window")
        self.btn_ai_rle.setCursor(Qt.PointingHandCursor)
        self.btn_ai_rle.clicked.connect(self._recapture_longer_rle)
        ai_ctrl.addWidget(self.btn_ai_rle)

        ai_hint = QLabel("Double-click any protocol row to apply & overlay frames on waveform")
        ai_hint.setStyleSheet("color: #94a3b8; font-size: 11px;")
        ai_ctrl.addSpacing(8)
        ai_ctrl.addWidget(ai_hint)
        ai_ctrl.addStretch()
        ai_lay.addLayout(ai_ctrl)

        self.tbl_auto_id = QTableWidget(0, 6)
        self.tbl_auto_id.setHorizontalHeaderLabels(
            ["Protocol", "Confidence", "Channels", "Detected Parameters", "Evidence / Decoded Preview", "Notes / Warnings"]
        )
        _style_readonly_table(self.tbl_auto_id)
        self.tbl_auto_id.setWordWrap(False)
        self.tbl_auto_id.verticalHeader().setDefaultSectionSize(28)
        hdr_ai = self.tbl_auto_id.horizontalHeader()
        hdr_ai.setSectionResizeMode(0, QHeaderView.Interactive)
        hdr_ai.setSectionResizeMode(1, QHeaderView.Interactive)
        hdr_ai.setSectionResizeMode(2, QHeaderView.Interactive)
        hdr_ai.setSectionResizeMode(3, QHeaderView.Interactive)
        hdr_ai.setSectionResizeMode(4, QHeaderView.Stretch)
        hdr_ai.setSectionResizeMode(5, QHeaderView.Stretch)
        self.tbl_auto_id.setColumnWidth(0, 125)
        self.tbl_auto_id.setColumnWidth(1, 95)
        self.tbl_auto_id.setColumnWidth(2, 175)
        self.tbl_auto_id.setColumnWidth(3, 250)
        self.tbl_auto_id.cellDoubleClicked.connect(lambda r, _c: self._apply_auto_id_row(r))
        ai_lay.addWidget(self.tbl_auto_id)
        self.ai_tab_widget = ai_tab
        self.last_auto_id: list[IdentifiedSignal] = []
        self.idx_tab_ai = self.tabs.addTab(ai_tab, "Auto Identify")

        # Tab 2: Protocol Decoders (Compact 2-row control header — never cramps!)
        dec_tab = QWidget()
        dec_lay = QVBoxLayout(dec_tab)
        dec_lay.setContentsMargins(8, 8, 8, 6)
        dec_lay.setSpacing(5)

        dec_row1 = QHBoxLayout()
        dec_row1.setSpacing(6)
        dec_row1.addWidget(QLabel("Protocol:"))
        self.cb_proto = QComboBox()
        self.cb_proto.addItems(["UART", "SPI", "I2C", "Manchester", "Parallel Bus"])
        self.cb_proto.currentTextChanged.connect(self._update_decoder_ui)
        dec_row1.addWidget(self.cb_proto)

        dec_row1.addWidget(_vsep())
        self.lbl_dec_a = QLabel("CH A (RX):")
        dec_row1.addWidget(self.lbl_dec_a)
        self.cb_dec_a = QComboBox()
        dec_row1.addWidget(self.cb_dec_a)

        self.lbl_dec_b = QLabel("CH B (Data A):")
        dec_row1.addWidget(self.lbl_dec_b)
        self.cb_dec_b = QComboBox()
        self.cb_dec_b.setPlaceholderText("Select data channel")
        dec_row1.addWidget(self.cb_dec_b)

        self.lbl_dec_c = QLabel("CH C (Data B):")
        dec_row1.addWidget(self.lbl_dec_c)
        self.cb_dec_c = QComboBox()
        self.cb_dec_c.addItem("None", None)
        dec_row1.addWidget(self.cb_dec_c)

        self.lbl_dec_d = QLabel("CH D (CS):")
        dec_row1.addWidget(self.lbl_dec_d)
        self.cb_dec_d = QComboBox()
        self.cb_dec_d.addItem("None", None)
        dec_row1.addWidget(self.cb_dec_d)

        for i in range(16):
            self.cb_dec_a.addItem(f"CH{i}", i)
            self.cb_dec_b.addItem(f"CH{i}", i)
            self.cb_dec_c.addItem(f"CH{i}", i)
            self.cb_dec_d.addItem(f"CH{i}", i)
        self.cb_dec_b.setCurrentIndex(1)
        dec_row1.addStretch()

        self.btn_decode = QPushButton(" Decode")
        self.btn_decode.setObjectName("primaryBtn")
        self.btn_decode.setIcon(_make_icon("play", "#ffffff", 12))
        self.btn_decode.setCursor(Qt.PointingHandCursor)
        self.btn_decode.clicked.connect(self._run_decoder)
        dec_row1.addWidget(self.btn_decode)

        self.btn_clr_dec = QPushButton("Clear Overlay")
        self.btn_clr_dec.clicked.connect(self._clear_overlay)
        dec_row1.addWidget(self.btn_clr_dec)
        dec_lay.addLayout(dec_row1)

        dec_row2 = QHBoxLayout()
        dec_row2.setSpacing(6)
        self.lbl_baud = QLabel("Baud/Rate:")
        dec_row2.addWidget(self.lbl_baud)
        self.sp_baud = QSpinBox()
        self.sp_baud.setRange(300, 10000000)
        self.sp_baud.setValue(115200)
        dec_row2.addWidget(self.sp_baud)

        self.btn_autobaud = QPushButton("Auto-Baud")
        self.btn_autobaud.setToolTip("Auto-detect UART baud rate via multi-candidate framing alignment on CH A")
        self.btn_autobaud.clicked.connect(self._auto_detect_baud)
        dec_row2.addWidget(self.btn_autobaud)

        self.cb_uart_par = QComboBox()
        self.cb_uart_par.addItems(["8N1", "8E1", "8O1"])
        dec_row2.addWidget(self.cb_uart_par)

        self.chk_uart_inv = QCheckBox("Inverted Polarity")
        self.chk_uart_inv.setToolTip("Inverted UART polarity (idle LOW, start HIGH)")
        dec_row2.addWidget(self.chk_uart_inv)

        self.cb_spi_mode = QComboBox()
        self.cb_spi_mode.addItems(["Mode 0 (0,0)", "Mode 1 (0,1)", "Mode 2 (1,0)", "Mode 3 (1,1)"])
        dec_row2.addWidget(self.cb_spi_mode)

        self.spi_direction = QComboBox()
        self.spi_direction.addItems(["Direction unknown", "A=MOSI, B=MISO", "A=MISO, B=MOSI"])
        self.spi_direction.setCurrentIndex(1)
        dec_row2.addWidget(self.spi_direction)

        self.chk_spi_cs_high = QCheckBox("CS Active-HIGH")
        self.chk_spi_cs_high.setToolTip("Check if SPI CS is Active-HIGH (default is Active-LOW)")
        dec_row2.addWidget(self.chk_spi_cs_high)

        self.cb_manch_mode = QComboBox()
        self.cb_manch_mode.addItems(["IEEE Auto", "Thomas Auto", "IEEE Manual", "Thomas Manual"])
        dec_row2.addWidget(self.cb_manch_mode)

        self.cb_par_width = QComboBox()
        self.cb_par_width.addItems(["4-bit", "8-bit", "16-bit"])
        self.cb_par_width.setCurrentIndex(1)
        dec_row2.addWidget(self.cb_par_width)

        dec_row2.addStretch()
        self.ed_dec_filter = QLineEdit()
        self.ed_dec_filter.setPlaceholderText("Filter decoded frames (e.g. 0x50, FE, A5)...")
        self.ed_dec_filter.setMaximumWidth(250)
        self.ed_dec_filter.textChanged.connect(self._filter_decoded_table)
        dec_row2.addWidget(self.ed_dec_filter)
        dec_lay.addLayout(dec_row2)

        self.tbl_dec = QTableWidget(0, 5)
        self.tbl_dec.setHorizontalHeaderLabels(["#", "Protocol", "Start (us)", "Label", "Details"])
        _style_readonly_table(self.tbl_dec)
        hdr_dec = self.tbl_dec.horizontalHeader()
        hdr_dec.setSectionResizeMode(0, QHeaderView.Interactive)
        hdr_dec.setSectionResizeMode(1, QHeaderView.Interactive)
        hdr_dec.setSectionResizeMode(2, QHeaderView.Interactive)
        hdr_dec.setSectionResizeMode(3, QHeaderView.Interactive)
        hdr_dec.setSectionResizeMode(4, QHeaderView.Stretch)
        self.tbl_dec.setColumnWidth(0, 52)
        self.tbl_dec.setColumnWidth(1, 82)
        self.tbl_dec.setColumnWidth(2, 118)
        self.tbl_dec.setColumnWidth(3, 180)
        self.tbl_dec.cellDoubleClicked.connect(self._zoom_to_decoded)
        dec_lay.addWidget(self.tbl_dec)
        self.dec_tab_widget = dec_tab
        self.idx_tab_dec = self.tabs.addTab(dec_tab, "Protocol Decoders")

        # Tab 3: Pulse Metrics
        self.tbl_metrics = QTableWidget(16, 8)
        self.tbl_metrics.setHorizontalHeaderLabels(
            ["Channel", "State", "Edges", "Frequency", "Period", "T_high", "T_low", "Duty %"]
        )
        _style_readonly_table(self.tbl_metrics)
        self.tbl_metrics.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.idx_tab_met = self.tabs.addTab(self.tbl_metrics, "Pulse Metrics (16 CH)")

        # Tab 4: 16-CH Skew Analyzer
        skew_tab = QWidget()
        skew_lay = QVBoxLayout(skew_tab)
        skew_lay.setContentsMargins(8, 8, 8, 6)
        skew_lay.setSpacing(6)
        skew_ctrl = QHBoxLayout()
        skew_ctrl.setSpacing(6)
        skew_ctrl.addWidget(QLabel("Reference Channel:"))
        self.cb_skew_ref = QComboBox()
        for i in range(16):
            self.cb_skew_ref.addItem(f"CH{i}", i)
        skew_ctrl.addWidget(self.cb_skew_ref)

        skew_ctrl.addWidget(QLabel("Edge:"))
        self.cb_skew_edge = QComboBox()
        self.cb_skew_edge.addItems(["rising", "falling"])
        skew_ctrl.addWidget(self.cb_skew_edge)

        self.btn_skew = QPushButton("Compute 16-CH Skew")
        self.btn_skew.setObjectName("primaryBtn")
        self.btn_skew.clicked.connect(self._run_skew)
        skew_ctrl.addWidget(self.btn_skew)

        self.btn_skew_csv = QPushButton("Export Skew CSV")
        self.btn_skew_csv.clicked.connect(self._export_skew_csv)
        skew_ctrl.addWidget(self.btn_skew_csv)
        skew_ctrl.addStretch()
        skew_lay.addLayout(skew_ctrl)

        self.tbl_skew = QTableWidget(16, 6)
        self.tbl_skew.setHorizontalHeaderLabels(
            ["Channel", "Matched Edges", "Mean Skew (ns)", "Min (ns)", "Max (ns)", "StdDev (ns)"]
        )
        _style_readonly_table(self.tbl_skew)
        self.tbl_skew.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        skew_lay.addWidget(self.tbl_skew)
        self.tabs.addTab(skew_tab, "16-CH Skew Analyzer")

        # Tab 5: Channel Manager & Per-Channel Deskew
        ch_tab = QWidget()
        ch_lay = QVBoxLayout(ch_tab)
        ch_lay.setContentsMargins(8, 8, 8, 6)
        ch_lay.setSpacing(6)
        ch_ctrl = QHBoxLayout()
        ch_ctrl.setSpacing(6)
        btn_apply_ch = QPushButton("Apply Channel Settings")
        btn_apply_ch.setObjectName("primaryBtn")
        btn_apply_ch.clicked.connect(self._apply_channel_table)
        ch_ctrl.addWidget(btn_apply_ch)

        btn_show_all = QPushButton("Show All 16")
        btn_show_all.clicked.connect(self._show_all_channels)
        ch_ctrl.addWidget(btn_show_all)

        btn_preset_esp = QPushButton("Load ESP32 Preset")
        btn_preset_esp.clicked.connect(self._load_esp32_preset)
        ch_ctrl.addWidget(btn_preset_esp)

        btn_reset_ch = QPushButton("Reset Defaults")
        btn_reset_ch.clicked.connect(self._reset_channel_defaults)
        ch_ctrl.addWidget(btn_reset_ch)

        ch_ctrl.addWidget(_vsep())
        btn_save_cfg = QPushButton("Save config.json")
        btn_save_cfg.clicked.connect(self._save_config_dialog)
        ch_ctrl.addWidget(btn_save_cfg)

        btn_load_cfg = QPushButton("Load config.json")
        btn_load_cfg.clicked.connect(self._load_config_dialog)
        ch_ctrl.addWidget(btn_load_cfg)
        ch_ctrl.addStretch()
        ch_lay.addLayout(ch_ctrl)

        self.tbl_ch = QTableWidget(16, 4)
        self.tbl_ch.setHorizontalHeaderLabels(["Channel", "Visible", "Custom Name", "Deskew (ns)"])
        self.tbl_ch.setAlternatingRowColors(True)
        self.tbl_ch.verticalHeader().setVisible(False)
        self.tbl_ch.verticalHeader().setDefaultSectionSize(28)
        hdr_ch = self.tbl_ch.horizontalHeader()
        hdr_ch.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        hdr_ch.setSectionResizeMode(1, QHeaderView.ResizeToContents)
        hdr_ch.setSectionResizeMode(2, QHeaderView.Stretch)
        hdr_ch.setSectionResizeMode(3, QHeaderView.Interactive)
        self.tbl_ch.setColumnWidth(3, 140)
        self.ch_chk_widgets: list[QCheckBox] = []
        self.ch_name_widgets: list[QLineEdit] = []
        self.ch_deskew_widgets: list[QDoubleSpinBox] = []

        for i in range(16):
            idx_item = QTableWidgetItem(f"  CH{i}  ")
            idx_item.setFlags(Qt.ItemIsEnabled)
            idx_item.setForeground(QColor(CHANNEL_COLORS[i]))
            idx_item.setFont(QFont("Consolas", 10, QFont.Bold))
            self.tbl_ch.setItem(i, 0, idx_item)

            chk_wrap = QWidget()
            chk_lay = QHBoxLayout(chk_wrap)
            chk_lay.setContentsMargins(0, 0, 0, 0)
            chk_lay.setAlignment(Qt.AlignCenter)
            chk = QCheckBox()
            chk.setChecked(True)
            chk_lay.addWidget(chk)
            self.ch_chk_widgets.append(chk)
            self.tbl_ch.setCellWidget(i, 1, chk_wrap)

            ed = QLineEdit(f"CH{i}")
            self.ch_name_widgets.append(ed)
            self.tbl_ch.setCellWidget(i, 2, ed)

            sp = QDoubleSpinBox()
            sp.setRange(-200.0, 200.0)
            sp.setSingleStep(0.5)
            sp.setDecimals(2)
            sp.setValue(0.0)
            self.ch_deskew_widgets.append(sp)
            self.tbl_ch.setCellWidget(i, 3, sp)

        ch_lay.addWidget(self.tbl_ch)
        self.tabs.addTab(ch_tab, "Channels && Deskew")

        sb = QStatusBar()
        self.lbl_hover = QLabel("")
        self.lbl_hover.setFont(QFont("Consolas", 10))
        self.lbl_hover.setStyleSheet("color: #79c0ff; padding-right: 10px;")
        sb.addPermanentWidget(self.lbl_hover)
        self.setStatusBar(sb)

        self._on_trig_mode_changed(self.cb_trig_mode.currentIndex())
        self._update_decoder_ui("UART")
        self._rebuild_y_axis()

    def _setup_shortcuts(self):
        QShortcut(QKeySequence("F"), self, activated=self._fit_all_view)
        QShortcut(QKeySequence("T"), self, activated=self._jump_to_trigger)
        QShortcut(QKeySequence("Ctrl+I"), self, activated=self._run_auto_identify)
        QShortcut(QKeySequence("Ctrl+S"), self, activated=self._save_session)
        QShortcut(QKeySequence("Ctrl+O"), self, activated=self._load_session)
        QShortcut(QKeySequence("Space"), self, activated=self._shortcut_capture)

    def _shortcut_capture(self):
        fw = QApplication.focusWidget()
        if isinstance(fw, (QLineEdit, QSpinBox, QDoubleSpinBox)):
            return
        if self.client is not None:
            self._start_capture()

    def _set_conn_badge(self, state: str, text: str):
        obj_map = {"off": "connBadgeOff", "on": "connBadgeOn", "busy": "connBadgeBusy"}
        self.lbl_conn_badge.setObjectName(obj_map.get(state, "connBadgeOff"))
        self.lbl_conn_badge.setText(text)
        self.lbl_conn_badge.style().unpolish(self.lbl_conn_badge)
        self.lbl_conn_badge.style().polish(self.lbl_conn_badge)

    def _on_trig_mode_changed(self, idx: int):
        # 0=Force, 1=Rise, 2=Fall, 3=Any, 4=Pattern Only
        self.cb_trig_ch.setEnabled(idx in (1, 2, 3))

    def _populate_depths(self, is_rle: bool):
        self.cb_depth.blockSignals(True)
        self.cb_depth.clear()
        opts = (512, 2048, 4096, 8192) if is_rle else (1024, 4096, 8192, 16384)
        unit = "RLE records" if is_rle else "raw samples"
        for d in opts:
            self.cb_depth.addItem(f"{d}", d)
            self.cb_depth.setItemData(self.cb_depth.count() - 1, f"{d:,} {unit}", Qt.ToolTipRole)
        self.cb_depth.setCurrentIndex(len(opts) - 1)
        self.cb_depth.blockSignals(False)

    def _on_rle_toggled(self, checked: bool):
        self._populate_depths(checked)
        self._update_window_estimate()

    def _on_ext_clk_toggled(self, checked: bool):
        self.cb_rate.setEnabled(not checked)
        self._update_window_estimate()

    def _update_window_estimate(self):
        if not hasattr(self, "lbl_win_est"):
            return
        if self.chk_ext_clk.isChecked():
            depth = self.cb_depth.currentData() or 0
            self.lbl_win_est.setText(f"Window: {depth:,} CH15 cyc")
            return
        s_div = self.cb_rate.currentData()
        depth = self.cb_depth.currentData()
        if s_div is None or depth is None:
            return
        fs_hz = (self.base_clk_mhz * 1e6) / (int(s_div) + 1)
        span_us = (int(depth) * 1e6) / fs_hz
        if self.chk_rle.isChecked():
            self.lbl_win_est.setText(f"MinSpan: {fmt_span_us(span_us)} (RLE)")
        else:
            self.lbl_win_est.setText(f"Window: {fmt_span_us(span_us)}")

    def _populate_rates(self, base_mhz: int):
        self.base_clk_mhz = base_mhz
        self.setWindowTitle(
            f"ET4356 — 16-Channel Logic Analyzer v1.8 ({base_mhz} MS/s · Raw + RLE · ExtClk · Auto Identify)"
        )
        self.cb_rate.blockSignals(True)
        self.cb_rate.clear()
        rate_presets = {
            108: [0, 1, 2, 3, 5, 8, 11, 17, 26, 53, 107, 215, 1079, 10799],
            100: [0, 1, 3, 4, 9, 19, 49, 99, 199, 999, 9999],
            99:  [0, 1, 2, 5, 8, 10, 17, 32, 98, 197, 989, 9899],
            90:  [0, 1, 2, 4, 5, 8, 9, 17, 44, 89, 179, 899, 8999],
        }
        divs = rate_presets.get(base_mhz, [0, 1, 2, 3, 5, 11, 23, 59, 119, 239, 1199, 11999])
        for d in divs:
            fs = (base_mhz * 1e6) / (d + 1)
            if fs >= 1e6:
                lbl = f"{fs / 1e6:.2f}".rstrip("0").rstrip(".") + " MHz"
            elif fs >= 1e3:
                lbl = f"{fs / 1e3:.2f}".rstrip("0").rstrip(".") + " kHz"
            else:
                lbl = f"{fs:.0f} Hz"
            self.cb_rate.addItem(f"{lbl} (/{d + 1})", d)
        self.cb_rate.blockSignals(False)
        self._update_window_estimate()

    def _refresh_ports(self):
        self.cb_port.clear()
        for dev, desc in list_serial_ports():
            short_desc = desc.split(" (COM")[0].strip()
            label = f"{dev} · {short_desc}"
            idx = self.cb_port.count()
            self.cb_port.addItem(label, dev)
            self.cb_port.setItemData(idx, f"{dev} — {desc}", Qt.ToolTipRole)

    def _toggle_connect(self):
        if self.client is not None:
            self.chk_auto.setChecked(False)
            self.client.close()
            self.client = None
            self.btn_connect.setText("Connect")
            self._set_conn_badge("off", "OFFLINE")
            self.lbl_cap_info.setText("Disconnected")
            self.statusBar().showMessage("Disconnected")
            return

        port = self.cb_port.currentData()
        if not port:
            QMessageBox.warning(self, "No Port", "No COM port selected.")
            return
        try:
            cli = LogicAnalyzerClient(port, baud=921600)
            info = cli.open()
            self.client = cli
            self._populate_rates(info.base_clk_mhz)
            self.chk_rle.setEnabled(info.has_rle)
            self.chk_ext_clk.setEnabled(info.has_ext_clk)
            self.btn_connect.setText("Disconnect")
            self._set_conn_badge("on", f"{port} · {info.base_clk_mhz} MHz")
            self.lbl_cap_info.setText(f"{info.ident} v{info.fw_major}.{info.fw_minor} | {info.base_clk_mhz} MHz | Ready")
            self.statusBar().showMessage(
                f"Connected to {info.ident} v{info.fw_major}.{info.fw_minor} on {port} "
                f"(RLE={'ON' if info.has_rle else 'NO'}, ExtClk={'ON' if info.has_ext_clk else 'NO'})"
            )
        except Exception as exc:
            QMessageBox.critical(self, "Connection Failed", str(exc))

    def _toggle_auto(self, checked: bool):
        if checked:
            if self.client is None:
                self.chk_auto.setChecked(False)
                return
            self.auto_timer.start()
        else:
            self.auto_timer.stop()

    def _auto_tick(self):
        if self.client is not None and (self.worker is None or not self.worker.isRunning()):
            self._start_capture()

    def _start_capture(self):
        if self.client is None:
            QMessageBox.warning(self, "Not Connected", "Connect to Tang Nano 9K first.")
            return
        if self.worker is not None and self.worker.isRunning():
            return

        s_div = int(self.cb_rate.currentData())
        rle_en = self.chk_rle.isChecked()
        ext_clk = self.chk_ext_clk.isChecked()
        depth = int(self.cb_depth.currentData())
        pre_pct = int(self.cb_pre.currentData())
        pre_n = min(depth - 1, (depth * pre_pct) // 100)

        mode_idx = self.cb_trig_mode.currentIndex()
        force_trig = (mode_idx == 0)
        edge_map = {0: EDGE_NONE, 1: EDGE_RISE, 2: EDGE_FALL, 3: EDGE_ANY, 4: EDGE_NONE}
        edge_mode = edge_map[mode_idx]
        trig_ch = int(self.cb_trig_ch.currentData())

        try:
            t_mask = int(self.ed_mask.text().strip() or "0", 16) & 0xFFFF
            t_val = int(self.ed_val.text().strip() or "0", 16) & 0xFFFF
        except ValueError:
            QMessageBox.warning(self, "Invalid Hex", "Mask and Val must be 16-bit hex (e.g. 0003).")
            return

        self.btn_capture.setEnabled(False)
        self.btn_capture.setText(" Armed...")
        self.btn_abort.setVisible(True)
        self.btn_abort.setEnabled(True)
        self._set_conn_badge("busy", "ARMED · WAIT")
        wait_hint = " (press physical S2 button on board)" if (mode_idx == 4 and t_mask == 0) else ""
        self.statusBar().showMessage(f"Armed / waiting for trigger{wait_hint}...")
        self._cancel_event = threading.Event()
        self.worker = CaptureWorker(
            self.client,
            dict(
                sample_div=s_div,
                total_entries=depth,
                pre_trig_entries=pre_n,
                rle_en=rle_en,
                ext_clk_en=ext_clk,
                force_trig=force_trig,
                edge_mode=edge_mode,
                trig_ch=trig_ch,
                trig_mask=t_mask,
                trig_val=t_val,
                wait_timeout_s=8.0 if (mode_idx == 4 and t_mask == 0) else 5.0,
            ),
            cancel_event=self._cancel_event,
        )
        self.worker.finished_ok.connect(self._on_capture_ok)
        self.worker.failed.connect(self._on_capture_err)
        self.worker.start()

    def _stop_capture(self):
        if self._cancel_event is not None:
            self._cancel_event.set()
        self.btn_abort.setEnabled(False)
        self.statusBar().showMessage("Aborting capture...")

    def _clear_stale_analysis(self):
        """Clear previous Auto Identify & Decoder tables when a new capture/session arrives."""
        self._cap_gen += 1
        self.last_auto_id = []
        if hasattr(self, "tbl_auto_id"):
            self.tbl_auto_id.setRowCount(0)
            self.tabs.setTabText(self.idx_tab_ai, "Auto Identify")
        if hasattr(self, "tbl_dec"):
            self.tbl_dec.setRowCount(0)
            self.tabs.setTabText(self.idx_tab_dec, "Protocol Decoders")
        self.decoded_spans = []
        self._clear_overlay()

    def _on_capture_ok(self, res: CaptureResult):
        self.btn_capture.setEnabled(True)
        self.btn_capture.setText(" Capture")
        self.btn_abort.setEnabled(False)
        self.btn_abort.setVisible(False)
        if hasattr(self, "empty_overlay"):
            self.empty_overlay.hide()
        if self.client is not None:
            port = self.cb_port.currentData() or ""
            self._set_conn_badge("on", f"{port} · {self.base_clk_mhz} MHz")
        self._clear_stale_analysis()
        self.last_capture = res
        self._update_metrics(res)
        self._render_waveform(res)
        mode_tag = "RLE" if res.is_rle else "RAW"
        if res.ext_clk:
            self.lbl_cap_info.setText(
                f"{mode_tag} | ExtClk(CH15) | N={res.samples.size} ({res.total_ticks} cyc) | "
                f"{res.transfer_ms:.0f} ms | CRC16=0x{res.crc16:04X}"
            )
        else:
            clk_tag = fmt_freq(res.sample_rate_hz)
            span_us = (res.total_ticks * 1e6) / res.sample_rate_hz
            self.lbl_cap_info.setText(
                f"{mode_tag} | {clk_tag} | N={res.samples.size} (Span={fmt_span_us(span_us)}) | "
                f"{res.transfer_ms:.0f} ms | CRC16=0x{res.crc16:04X}"
            )
        active_cnt = sum(1 for e in self._last_edge_counts if e > 0)
        extra_tip = ""
        if active_cnt == 0 and not res.is_rle and not res.ext_clk:
            extra_tip = " — 0 transitions in short Raw window; enable 'RLE' for a much longer capture!"
        self.statusBar().showMessage(
            f"Captured {res.samples.size:,} {'records' if res.is_rle else 'samples'} "
            f"({res.total_ticks:,} ticks, {active_cnt} active CH) in {res.transfer_ms:.0f} ms{extra_tip}"
        )

    def _on_capture_err(self, msg: str):
        self.btn_capture.setEnabled(True)
        self.btn_capture.setText(" Capture")
        self.btn_abort.setEnabled(False)
        self.btn_abort.setVisible(False)
        if self.client is not None:
            port = self.cb_port.currentData() or ""
            self._set_conn_badge("on", f"{port} · {self.base_clk_mhz} MHz")
        self.chk_auto.setChecked(False)
        self.statusBar().showMessage(f"Capture error: {msg}")

    def _effective_visible_channels(self) -> list[int]:
        vis = [i for i in range(16) if self.ch_visible[i]]
        if self._active_only and self.last_capture is not None:
            act = [i for i in vis if self._last_edge_counts[i] > 0]
            if act:
                vis = act
        return vis if vis else [0]

    def _rebuild_y_axis(self):
        for g in self.lane_guides:
            self.plot.removeItem(g)
        self.lane_guides.clear()
        for b in self.lane_bands:
            self.plot.removeItem(b)
        self.lane_bands.clear()

        vis = self._effective_visible_channels()
        self.ch_row_map = {}
        ticks = []
        tick_colors: dict[str, QColor] = {}
        total = len(vis)
        for idx, ch in enumerate(vis):
            y_base = total - 1 - idx
            self.ch_row_map[ch] = y_base
            ch_label = self.ch_names[ch]
            ticks.append((y_base + 0.36, ch_label))
            tick_colors[ch_label] = QColor(CHANNEL_COLORS[ch])
            if idx % 2 == 1:
                band = pg.LinearRegionItem(
                    values=(y_base - 0.14, y_base + 0.85),
                    orientation="horizontal",
                    movable=False,
                    brush=QColor(255, 255, 255, 7),
                    pen=pg.mkPen(None),
                )
                band.setZValue(-20)
                self.plot.addItem(band)
                self.lane_bands.append(band)
            # Subtle horizontal baseline separator per channel lane
            guide = pg.InfiniteLine(
                pos=y_base - 0.14, angle=0,
                pen=pg.mkPen("#1b2538", width=1.0),
            )
            guide.setZValue(-10)
            self.plot.addItem(guide)
            self.lane_guides.append(guide)
        if hasattr(self, "left_axis"):
            self.left_axis.set_tick_colors(tick_colors)
        self.plot.getAxis("left").setTicks([ticks])
        self.plot.setYRange(-0.4, total + 0.25)

    def _render_waveform(self, res: CaptureResult):
        self._clear_overlay()
        self._rebuild_y_axis()
        if res.ext_clk:
            self.plot.setLabel("bottom", "External Clock Cycles relative to Trigger (CH15)")
        else:
            self.plot.setLabel("bottom", "Time relative to Trigger (us)")

        # Precompute shared time axis once across all 16 channels
        n = res.samples.size
        base_times = None
        if n > 0:
            scale = 1.0 if res.ext_clk else (1e6 / res.sample_rate_hz)
            if res.is_rle and res.tick_starts is not None and res.counts is not None:
                base_start = (res.tick_starts.astype(np.float64) - float(res.trig_tick)) * scale
                base_end = (float(res.total_ticks) - float(res.trig_tick)) * scale
            else:
                base_start = (np.arange(n, dtype=np.float64) - float(res.trig_offset)) * scale
                base_end = (float(n) - float(res.trig_offset)) * scale
            base_times = (base_start, base_end)

        x_min, x_max = None, None
        for ch in range(16):
            if ch not in self.ch_row_map:
                self.curves[ch].setData([], [])
                continue
            xs, bits = res.to_time_edges_us(ch, deskew_ns=self.ch_deskew_ns[ch], _base_times=base_times)
            y_base = float(self.ch_row_map[ch])
            self.curves[ch].setData(xs, y_base + bits * 0.70)
            if xs.size:
                x_min = xs[0] if x_min is None else min(x_min, xs[0])
                x_max = xs[-1] if x_max is None else max(x_max, xs[-1])
        if x_min is not None and x_max is not None:
            self._full_x_range = (float(x_min), float(x_max))
            span = max(float(x_max - x_min), 1.0)
            # Show clean initial window: full view for short spans, or 30% centered around trigger for long RLE
            vis_x0 = float(x_min)
            vis_x1 = float(x_max) if span <= 500.0 else float(min(x_max, x_min + span * 0.30))
            self.plot.setXRange(vis_x0, vis_x1, padding=0.02)
            vis_w = max(vis_x1 - vis_x0, 1.0)
            ca = 0.0 if (vis_x0 <= 0.0 <= vis_x1) else (vis_x0 + 0.15 * vis_w)
            cb = min(vis_x1, ca + 0.15 * vis_w)
            self.cursor_a.blockSignals(True)
            self.cursor_b.blockSignals(True)
            self.cursor_a.setValue(ca)
            self.cursor_b.setValue(cb)
            self.cursor_a.blockSignals(False)
            self.cursor_b.blockSignals(False)
        self._update_cursors()

    def _fit_all_view(self):
        if self._full_x_range is not None:
            self.plot.setXRange(self._full_x_range[0], self._full_x_range[1], padding=0.02)

    def _zoom_x(self, factor: float):
        (x0, x1), _ = self.plot.viewRange()
        cx = 0.5 * (x0 + x1)
        half = max((x1 - x0) * 0.5 * factor, 0.05)
        self.plot.setXRange(cx - half, cx + half, padding=0.0)

    def _jump_to_trigger(self):
        (x0, x1), _ = self.plot.viewRange()
        half = max((x1 - x0) * 0.5, 5.0)
        self.plot.setXRange(-half * 0.35, half * 1.65, padding=0.0)

    def _zoom_to_cursors(self):
        ta = float(self.cursor_a.value())
        tb = float(self.cursor_b.value())
        lo, hi = min(ta, tb), max(ta, tb)
        span = max(hi - lo, 0.5)
        pad = span * 0.15
        self.plot.setXRange(lo - pad, hi + pad, padding=0.0)

    def _toggle_active_only(self, checked: bool):
        self._active_only = checked
        if self.last_capture is not None:
            self._render_waveform(self.last_capture)

    def _on_plot_mouse_moved(self, evt):
        if self.last_capture is None:
            return
        pos = evt[0]
        if not self.plot.sceneBoundingRect().contains(pos):
            return
        mp = self.plot.plotItem.vb.mapSceneToView(pos)
        x_val = float(mp.x())
        y_val = float(mp.y())
        # Identify closest channel lane
        hovered_ch = None
        for ch, y_base in self.ch_row_map.items():
            if y_base - 0.2 <= y_val <= y_base + 0.85:
                hovered_ch = ch
                break
        res = self.last_capture
        unit = "cyc" if res.ext_clk else "us"
        if hovered_ch is not None:
            scale = 1.0 if res.ext_clk else (res.sample_rate_hz * 1e-6)
            tick = int(round(x_val * scale + res.trig_tick))
            bit = res.sample_at_tick(hovered_ch, tick)
            self.lbl_hover.setText(f"{self.ch_names[hovered_ch]} = {bit}   @   {x_val:+.3f} {unit}")
        else:
            self.lbl_hover.setText(f"@ {x_val:+.3f} {unit}")

    def _update_cursors(self):
        ta = float(self.cursor_a.value())
        tb = float(self.cursor_b.value())
        if hasattr(self, "cursor_region"):
            self.cursor_region.setRegion((min(ta, tb), max(ta, tb)))
        dt = abs(tb - ta)
        if self.last_capture is not None and self.last_capture.ext_clk:
            self.lbl_cursor.setText(
                f"A = {ta:+.1f} cyc  |  B = {tb:+.1f} cyc  |  dCyc = {dt:.1f}"
            )
            return
        freq = (1e6 / dt) if dt > 1e-9 else None
        self.lbl_cursor.setText(
            f"A = {ta:.3f} us  |  B = {tb:.3f} us  |  dT = {dt:.3f} us ({fmt_freq(freq)})"
        )

    def _update_metrics(self, res: CaptureResult):
        metrics = measure_all_channels(res.samples, res.sample_rate_hz, tick_starts=res.tick_starts)
        self._last_edge_counts = [m.edge_count for m in metrics]
        active_cnt = sum(1 for m in metrics if m.edge_count > 0)
        self.tabs.setTabText(self.idx_tab_met, f"Pulse Metrics ({active_cnt}/16 active)")
        mono = QFont("Consolas", 10)
        for row, m in enumerate(metrics):
            if res.ext_clk:
                vals = [
                    self.ch_names[m.ch],
                    m.level_str,
                    str(m.edge_count),
                    "N/A (ExtClk)",
                    "N/A",
                    "N/A",
                    "N/A",
                    "N/A",
                ]
            else:
                vals = [
                    self.ch_names[m.ch],
                    m.level_str,
                    str(m.edge_count),
                    fmt_freq(m.freq_hz),
                    fmt_time_ns(m.period_ns),
                    fmt_time_ns(m.t_high_ns),
                    fmt_time_ns(m.t_low_ns),
                    f"{m.duty_pct:.2f}%" if m.duty_pct is not None else "-",
                ]
            for col, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                if col >= 2:
                    item.setFont(mono)
                    item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                if m.edge_count > 0:
                    item.setForeground(QColor(CHANNEL_COLORS[m.ch] if col == 0 else "#f1f5f9"))
                else:
                    item.setForeground(QColor("#94a3b8"))
                self.tbl_metrics.setItem(row, col, item)

    def _update_decoder_ui(self, proto: str):
        is_uart = (proto == "UART")
        is_spi = (proto == "SPI")
        is_i2c = (proto == "I2C")
        is_manch = (proto == "Manchester")
        is_par = (proto == "Parallel Bus")

        # Update contextual channel labels so user always knows exact role!
        if is_uart:
            self.lbl_dec_a.setText("RX/TX:")
            self.lbl_dec_b.setText("CH B:")
            self.lbl_dec_c.setText("CH C:")
            self.lbl_dec_d.setText("CH D:")
        elif is_spi:
            self.lbl_dec_a.setText("SCLK:")
            self.lbl_dec_b.setText("DATA A:")
            self.lbl_dec_c.setText("DATA B:")
            self.lbl_dec_d.setText("CS:")
        elif is_i2c:
            self.lbl_dec_a.setText("SCL:")
            self.lbl_dec_b.setText("SDA:")
            self.lbl_dec_c.setText("CH C:")
            self.lbl_dec_d.setText("CH D:")
        elif is_manch:
            self.lbl_dec_a.setText("DATA:")
            self.lbl_dec_b.setText("CH B:")
            self.lbl_dec_c.setText("CH C:")
            self.lbl_dec_d.setText("CH D:")
        else:
            self.lbl_dec_a.setText("Base CH:")
            self.lbl_dec_b.setText("CH B:")
            self.lbl_dec_c.setText("Clk (opt):")
            self.lbl_dec_d.setText("CH D:")

        self.lbl_baud.setVisible(is_uart or is_manch)
        self.sp_baud.setVisible(is_uart or is_manch)
        self.btn_autobaud.setVisible(is_uart)
        self.cb_uart_par.setVisible(is_uart)
        self.chk_uart_inv.setVisible(is_uart)
        self.cb_spi_mode.setVisible(is_spi)
        self.spi_direction.setVisible(is_spi)
        self.chk_spi_cs_high.setVisible(is_spi)
        self.cb_manch_mode.setVisible(is_manch)
        self.cb_par_width.setVisible(is_par)

        show_b = is_spi or is_i2c
        show_c = is_spi or is_par
        show_d = is_spi
        self.lbl_dec_b.setVisible(show_b)
        self.cb_dec_b.setVisible(show_b)
        self.cb_dec_b.setEnabled(show_b)
        self.lbl_dec_c.setVisible(show_c)
        self.cb_dec_c.setVisible(show_c)
        self.cb_dec_c.setEnabled(show_c)
        self.lbl_dec_d.setVisible(show_d)
        self.cb_dec_d.setVisible(show_d)
        self.cb_dec_d.setEnabled(show_d)

    def _auto_detect_baud(self):
        if self.last_capture is None:
            return
        if self.last_capture.ext_clk:
            self.statusBar().showMessage("Auto-Baud requires real-time internal clock (disabled in ExtClk mode)")
            return
        ch_a = int(self.cb_dec_a.currentData())
        est = detect_uart_baud(
            self.last_capture.samples, ch_a, self.last_capture.sample_rate_hz,
            tick_starts=self.last_capture.tick_starts,
            total_ticks=self.last_capture.total_ticks,
        )
        if est is None:
            self.statusBar().showMessage(f"Auto-Baud: not enough edges on {self.ch_names[ch_a]}")
        else:
            self.sp_baud.setValue(est)
            self.statusBar().showMessage(f"Auto-Baud detected {est:,} bps on {self.ch_names[ch_a]}")

    def _clear_overlay(self):
        for it in self.overlay_items:
            self.plot.removeItem(it)
        self.overlay_items.clear()

    def _filter_decoded_table(self, query: str):
        q = query.strip().lower()
        for r in range(self.tbl_dec.rowCount()):
            if not q:
                self.tbl_dec.setRowHidden(r, False)
                continue
            matched = False
            for c in range(self.tbl_dec.columnCount()):
                it = self.tbl_dec.item(r, c)
                if it is not None and q in it.text().lower():
                    matched = True
                    break
            self.tbl_dec.setRowHidden(r, not matched)

    def _run_decoder(self):
        if self.last_capture is None:
            return
        res = self.last_capture
        proto = self.cb_proto.currentText()
        ch_a = int(self.cb_dec_a.currentData())
        ch_b = self.cb_dec_b.currentData()
        ch_c = self.cb_dec_c.currentData()
        ch_d = self.cb_dec_d.currentData()
        extra_msg = ""
        if proto in ("SPI", "I2C") and ch_b is None:
            self.tbl_dec.setRowCount(0)
            self.decoded_spans = []
            self._clear_overlay()
            self.tabs.setTabText(self.idx_tab_dec, "Protocol Decoders")
            self.statusBar().showMessage("Select the data channel (DATA A / SDA), then click Decode.")
            return

        if proto == "UART":
            if res.ext_clk:
                QMessageBox.information(
                    self, "External Clock State Mode",
                    "UART decoding requires real-time internal sampling clock.\n"
                    "Disable 'Ext Clk (CH15)' to decode UART."
                )
                return
            par_code = self.cb_uart_par.currentText()[1]  # 'N', 'E', or 'O'
            items = decode_uart(
                res.samples, ch_a, res.sample_rate_hz,
                baud=int(self.sp_baud.value()),
                parity=par_code,
                idle_high=not self.chk_uart_inv.isChecked(),
                tick_starts=res.tick_starts, total_ticks=res.total_ticks,
            )
            overlay_ch = ch_a
        elif proto == "SPI":
            mode = self.cb_spi_mode.currentIndex()
            items = decode_spi(
                res.samples, ch_a, ch_b, ch_c, ch_d,
                cpol=(mode >> 1) & 1, cpha=mode & 1,
                cs_active_low=not self.chk_spi_cs_high.isChecked(),
                tick_starts=res.tick_starts,
                neutral_data=self.spi_direction.currentIndex() == 0,
                data_a_is_miso=self.spi_direction.currentIndex() == 2,
            )
            overlay_ch = ch_b
        elif proto == "I2C":
            items = decode_i2c(res.samples, ch_a, ch_b, tick_starts=res.tick_starts)
            overlay_ch = ch_b
        elif proto == "Manchester":
            if res.ext_clk:
                QMessageBox.information(
                    self, "External Clock State Mode",
                    "Manchester decoding requires real-time internal sampling clock."
                )
                return
            m_txt = self.cb_manch_mode.currentText()
            conv = "thomas" if "Thomas" in m_txt else "ieee"
            rate = 0.0 if "Auto" in m_txt else float(self.sp_baud.value())
            items, eff_rate = decode_manchester(
                res.samples, ch_a, res.sample_rate_hz,
                bitrate_hz=rate, convention=conv,
                tick_starts=res.tick_starts,
            )
            if eff_rate > 0:
                extra_msg = f" @ {eff_rate / 1e3:.2f} kbps ({conv.upper()})"
            overlay_ch = ch_a
        else:
            width = int(self.cb_par_width.currentText().split("-")[0])
            items = decode_parallel(
                res.samples, base_ch=ch_a, width=width, ch_clk=ch_c,
                tick_starts=res.tick_starts, total_ticks=res.total_ticks,
            )
            overlay_ch = ch_a

        self._clear_overlay()
        self.decoded_spans = []
        scale = 1.0 if res.ext_clk else (1e6 / res.sample_rate_hz)
        shift = 0.0 if res.ext_clk else (self.ch_deskew_ns[overlay_ch] * 1e-3)
        trig_t = res.trig_tick
        self.tbl_dec.setRowCount(len(items))
        self.tbl_dec.horizontalHeaderItem(2).setText("Start (cycle)" if res.ext_clk else "Start (us)")
        mono_bold = QFont("Consolas", 10, QFont.Bold)
        mono = QFont("Consolas", 10)
        n_err = 0
        ok_x: list[float] = []
        ok_y: list[float] = []
        err_x: list[float] = []
        err_y: list[float] = []
        has_lane = overlay_ch in self.ch_row_map
        y_base = float(self.ch_row_map[overlay_ch]) if has_lane else 0.0
        for idx, it in enumerate(items):
            if it.is_error:
                n_err += 1
            t_start = (it.start_idx - trig_t) * scale + shift
            t_end = (max(it.end_idx, it.start_idx + 1) - trig_t) * scale + shift
            self.decoded_spans.append((t_start, t_end))
            row_vals = [str(idx + 1), it.protocol, f"{t_start:.3f}", it.label, it.detail]
            for c, txt in enumerate(row_vals):
                cell = QTableWidgetItem(txt)
                cell.setToolTip(txt)
                if c in (0, 2):
                    cell.setFont(mono)
                    cell.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                elif c == 3:
                    cell.setFont(mono_bold)
                if it.is_error:
                    cell.setForeground(QColor("#f87171"))
                elif c == 3:
                    cell.setForeground(QColor("#fde047"))
                self.tbl_dec.setItem(idx, c, cell)
            if idx < 120 and has_lane:
                color_hex = "#f87171" if it.is_error else "#fde047"
                bx = err_x if it.is_error else ok_x
                by = err_y if it.is_error else ok_y
                bx.extend((t_start, t_start, t_end, t_end, float("nan")))
                by.extend((y_base + 0.72, y_base + 0.88, y_base + 0.88, y_base + 0.72, float("nan")))
                txt_item = pg.TextItem(
                    text=it.label,
                    color=color_hex,
                    fill=(17, 24, 39, 220),
                    anchor=(0.5, 1.0),
                )
                txt_item.setPos(0.5 * (t_start + t_end), y_base + 0.90)
                self.plot.addItem(txt_item)
                self.overlay_items.append(txt_item)
        if ok_x:
            ok_curve = pg.PlotCurveItem(
                x=np.array(ok_x[:-1], dtype=np.float64),
                y=np.array(ok_y[:-1], dtype=np.float64),
                pen=pg.mkPen("#fde047", width=1.6),
                connect="finite",
            )
            self.plot.addItem(ok_curve)
            self.overlay_items.append(ok_curve)
        if err_x:
            err_curve = pg.PlotCurveItem(
                x=np.array(err_x[:-1], dtype=np.float64),
                y=np.array(err_y[:-1], dtype=np.float64),
                pen=pg.mkPen("#f87171", width=1.6),
                connect="finite",
            )
            self.plot.addItem(err_curve)
            self.overlay_items.append(err_curve)
        err_tag = f", {n_err} err" if n_err else ""
        self.tabs.setTabText(self.idx_tab_dec, f"Protocol Decoders ({len(items)}{err_tag})")
        self._filter_decoded_table(self.ed_dec_filter.text())
        self.statusBar().showMessage(
            f"Decoded {len(items)} {proto} frames{extra_msg}{err_tag} (double-click row to snap A/B cursors & zoom)"
        )

    def _zoom_to_decoded(self, row: int, _col: int):
        if hasattr(self, "decoded_spans") and row < len(self.decoded_spans):
            t_start, t_end = self.decoded_spans[row]
            span = max(t_end - t_start, 2.0)
            self.cursor_a.setValue(t_start)
            self.cursor_b.setValue(t_end)
            self._update_cursors()
            self.plot.setXRange(t_start - span * 0.8, t_end + span * 1.2, padding=0.0)
            return
        item = self.tbl_dec.item(row, 2)
        if item is None:
            return
        t_us = float(item.text())
        self.plot.setXRange(t_us - 20.0, t_us + 80.0, padding=0.0)

    def _run_auto_identify(self):
        if self.last_capture is None:
            QMessageBox.information(self, "No Data", "Capture or load a waveform first.")
            return
        if self.ai_worker is not None and self.ai_worker.isRunning():
            return
        self.btn_auto_id.setEnabled(False)
        self.btn_ai_run.setEnabled(False)
        self.btn_auto_id.setText(" Scanning...")
        self.statusBar().showMessage("Running Auto Identify across 16 channels in background...")
        self.ai_worker = AutoIdentifyWorker(self.last_capture, self.ch_names, self._cap_gen)
        self.ai_worker.finished_ok.connect(self._on_auto_identify_ok)
        self.ai_worker.failed.connect(self._on_auto_identify_err)
        self.ai_worker.start()

    def _on_auto_identify_ok(self, cap_gen: int, findings: list[IdentifiedSignal]):
        self.btn_auto_id.setEnabled(True)
        self.btn_ai_run.setEnabled(True)
        self.btn_auto_id.setText(" Auto Identify")
        if cap_gen != self._cap_gen:
            return
        self.last_auto_id = findings
        self.tbl_auto_id.setRowCount(len(findings))
        conf_styles = {
            "HIGH": ("#4ade80", "#10281b"),
            "MEDIUM": ("#fbbf24", "#2b2110"),
            "CANDIDATE": ("#60a5fa", "#12233d"),
            "INCOMPLETE": ("#f87171", "#2c1419"),
        }
        bold_font = QFont("Segoe UI", 10, QFont.Bold)
        mono = QFont("Consolas", 10)
        for row, f in enumerate(findings):
            ch_str = ", ".join(f"{k}=CH{v}" for k, v in f.channel_roles.items()) if f.channel_roles else "-"
            vals = [f.protocol, f.confidence, ch_str, f.params_str, f.evidence, f.warning or "-"]
            for col, txt in enumerate(vals):
                cell = QTableWidgetItem(txt)
                cell.setToolTip(txt)
                if col == 0:
                    cell.setFont(bold_font)
                elif col == 1 and f.confidence in conf_styles:
                    fg, bg = conf_styles[f.confidence]
                    cell.setForeground(QColor(fg))
                    cell.setBackground(QColor(bg))
                    cell.setFont(bold_font)
                    cell.setTextAlignment(Qt.AlignCenter)
                elif col in (2, 4):
                    cell.setFont(mono)
                elif col == 5 and f.warning:
                    cell.setForeground(QColor("#f59e0b"))
                self.tbl_auto_id.setItem(row, col, cell)
        self.tabs.setTabText(self.idx_tab_ai, f"Auto Identify ({len(findings)})")
        self.tabs.setCurrentWidget(self.ai_tab_widget)
        self.statusBar().showMessage(
            f"Auto Identify found {len(findings)} signal group(s) — double-click a protocol row to apply & decode"
        )

    def _on_auto_identify_err(self, cap_gen: int, msg: str):
        self.btn_auto_id.setEnabled(True)
        self.btn_ai_run.setEnabled(True)
        self.btn_auto_id.setText(" Auto Identify")
        if cap_gen == self._cap_gen:
            self.statusBar().showMessage(f"Auto Identify error: {msg}")

    def _apply_selected_auto_id(self):
        row = self.tbl_auto_id.currentRow()
        if row >= 0:
            self._apply_auto_id_row(row)

    def _apply_auto_id_row(self, row: int):
        if row < 0 or row >= len(self.last_auto_id):
            return
        f = self.last_auto_id[row]
        p = f.apply_params
        if not p:
            self.statusBar().showMessage(f"{f.protocol} ({f.params_str}) — no interactive protocol decoder to apply")
            return
        proto = p["proto"]
        self.cb_proto.setCurrentText(proto)
        if "ch_a" in p:
            self.cb_dec_a.setCurrentIndex(int(p["ch_a"]))
        if "ch_b" in p and p["ch_b"] is not None:
            self.cb_dec_b.setCurrentIndex(int(p["ch_b"]))
        if "ch_c" in p:
            self.cb_dec_c.setCurrentIndex(0 if p["ch_c"] is None else int(p["ch_c"]) + 1)
        if "ch_d" in p:
            self.cb_dec_d.setCurrentIndex(0 if p["ch_d"] is None else int(p["ch_d"]) + 1)
        if proto == "UART":
            self.sp_baud.setValue(int(p.get("baud", 115200)))
            par_map = {"N": 0, "E": 1, "O": 2}
            self.cb_uart_par.setCurrentIndex(par_map.get(p.get("parity", "N"), 0))
            self.chk_uart_inv.setChecked(bool(p.get("invert", False)))
        elif proto == "SPI":
            ch_b_val = p.get("ch_b", None)
            self.cb_dec_b.setCurrentIndex(-1 if ch_b_val is None else int(ch_b_val))
            self.cb_dec_c.setCurrentIndex(self.cb_dec_c.findData(p["ch_c"]) if p.get("ch_c") is not None else 0)
            self.spi_direction.setCurrentIndex(0)
            self.cb_spi_mode.setCurrentIndex(int(p.get("spi_mode", 0)))
            self.chk_spi_cs_high.setChecked(bool(p.get("cs_active_high", False)))
        self.tabs.setCurrentWidget(self.dec_tab_widget)
        self._run_decoder()

    def _recapture_longer_rle(self):
        self.chk_ext_clk.setChecked(False)
        self.chk_rle.setChecked(True)
        self.cb_depth.setCurrentIndex(self.cb_depth.count() - 1)  # max 8192 RLE records
        self.cb_trig_mode.setCurrentIndex(0)  # Force (Auto) so it always captures immediately
        if self.client is not None:
            self._start_capture()
        else:
            self.statusBar().showMessage("Configured RLE 8192 + Force Trigger — connect to board and click Capture")

    def _run_skew(self):
        if self.last_capture is None:
            return
        if self.last_capture.ext_clk:
            QMessageBox.information(
                self, "External Clock State Mode",
                "Inter-channel Skew (ns) requires real-time internal sampling clock.\n"
                "Disable 'Ext Clk (CH15)' to measure timing skew."
            )
            return
        ref_ch = int(self.cb_skew_ref.currentData())
        edge = self.cb_skew_edge.currentText()
        rows = measure_skew_table(
            self.last_capture.samples, self.last_capture.sample_rate_hz,
            ref_ch=ref_ch, edge_type=edge,
            tick_starts=self.last_capture.tick_starts,
            deskew_ns=self.ch_deskew_ns,
        )
        mono = QFont("Consolas", 10)
        for r_idx, r in enumerate(rows):
            vals = [
                self.ch_names[r.ch] + (" (REF)" if r.ch == ref_ch else ""),
                str(r.matched_edges),
                f"{r.mean_skew_ns:+.2f}" if r.mean_skew_ns is not None else "-",
                f"{r.min_skew_ns:+.2f}" if r.min_skew_ns is not None else "-",
                f"{r.max_skew_ns:+.2f}" if r.max_skew_ns is not None else "-",
                f"{r.std_skew_ns:.2f}" if r.std_skew_ns is not None else "-",
            ]
            for c, txt in enumerate(vals):
                cell = QTableWidgetItem(txt)
                if c >= 1:
                    cell.setFont(mono)
                    cell.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                if r.ch == ref_ch:
                    cell.setForeground(QColor("#facc15"))
                elif r.matched_edges == 0:
                    cell.setForeground(QColor("#94a3b8"))
                self.tbl_skew.setItem(r_idx, c, cell)
        self.statusBar().showMessage(f"Computed 16-CH skew relative to {self.ch_names[ref_ch]} ({edge} edges)")

    def _export_skew_csv(self):
        path, _ = QFileDialog.getSaveFileName(self, "Export Skew CSV", "skew_16ch.csv", "CSV Files (*.csv)")
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["Channel", "MatchedEdges", "MeanSkew_ns", "Min_ns", "Max_ns", "StdDev_ns"])
            for r in range(16):
                w.writerow([self.tbl_skew.item(r, c).text() if self.tbl_skew.item(r, c) else "" for c in range(6)])
        self.statusBar().showMessage(f"Exported skew table to {path}")

    def _export_rate(self):
        if not self.last_capture.ext_clk:
            return self.last_capture.sample_rate_hz
        rate, ok = QInputDialog.getInt(
            self, "External clock", "For a uniform CH15 clock, enter its known frequency (Hz).\n"
            "For an unknown or variable clock, cancel and export Cycle CSV.",
            1, 1, self.last_capture.base_clk_mhz * 1_000_000,
        )
        return rate if ok else None

    def _export_vcd(self):
        if self.last_capture is None:
            QMessageBox.information(self, "No Data", "Capture a waveform first.")
            return
        path, _ = QFileDialog.getSaveFileName(self, "Export VCD", "la16_capture.vcd", "VCD Files (*.vcd)")
        if not path:
            return
        rate = self._export_rate()
        if rate is None:
            return
        export_vcd(
            path,
            self.last_capture.samples,
            rate,
            channel_names=self.ch_names,
            tick_starts=self.last_capture.tick_starts,
            total_ticks=self.last_capture.total_ticks,
        )
        self.statusBar().showMessage(f"Exported VCD with custom channel names to {path}")

    def _export_sr(self):
        if self.last_capture is None:
            QMessageBox.information(self, "No Data", "Capture a waveform first.")
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "Export Sigrok / PulseView (.sr)", "la16_capture.sr", "Sigrok Session (*.sr)"
        )
        if not path:
            return
        rate = self._export_rate()
        if rate is None:
            return
        n_written, trunc = export_sigrok_sr(
            path,
            self.last_capture.samples,
            rate,
            channel_names=self.ch_names,
            counts=self.last_capture.counts if self.last_capture.is_rle else None,
        )
        msg = f"Exported Sigrok .sr ({n_written:,} samples) to {path}"
        if trunc:
            msg += " [RLE capped at 4M samples]"
        self.statusBar().showMessage(msg)

    def _export_csv(self):
        if self.last_capture is None:
            QMessageBox.information(self, "No Data", "Capture a waveform first.")
            return
        path, _ = QFileDialog.getSaveFileName(self, "Export Transition CSV", "la16_capture.csv", "CSV Files (*.csv)")
        if not path:
            return
        rows = export_csv(
            path,
            self.last_capture.samples,
            self.last_capture.sample_rate_hz,
            channel_names=self.ch_names,
            tick_starts=self.last_capture.tick_starts,
            trig_tick=self.last_capture.trig_tick,
            ext_clk=self.last_capture.ext_clk,
        )
        self.statusBar().showMessage(f"Exported {rows:,} transition rows to {path}")

    def _export_png(self):
        path, _ = QFileDialog.getSaveFileName(self, "Save Waveform Screenshot", "la16_waveform.png", "PNG Image (*.png)")
        if not path:
            return
        pix = self.plot.grab()
        pix.save(path, "PNG")
        self.statusBar().showMessage(f"Saved high-res waveform screenshot to {path}")

    def _save_session(self):
        if self.last_capture is None:
            QMessageBox.information(self, "No Data", "Capture a waveform first.")
            return
        default_dir = CAPTURES_DIR if os.path.isdir(CAPTURES_DIR) else ""
        path, _ = QFileDialog.getSaveFileName(
            self, "Save Session", os.path.join(default_dir, "la16_session.la16.npz"), "LA16 Session (*.la16.npz *.npz)"
        )
        if not path:
            return
        save_session(path, self.last_capture, self.ch_names, self.ch_visible, self.ch_deskew_ns)
        self.statusBar().showMessage(f"Saved lossless session to {path}")

    def _load_session(self):
        default_dir = CAPTURES_DIR if os.path.isdir(CAPTURES_DIR) else ""
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Session", default_dir, "LA16 Session (*.la16.npz *.npz)"
        )
        if not path:
            return
        try:
            res, meta = load_session(path)
        except Exception as e:
            QMessageBox.warning(self, "Load Error", f"Could not load session:\n{e}")
            return
        for i in range(16):
            if "channel_names" in meta and i < len(meta["channel_names"]):
                self.ch_name_widgets[i].setText(str(meta["channel_names"][i]))
            if "channel_visible" in meta and i < len(meta["channel_visible"]):
                self.ch_chk_widgets[i].setChecked(bool(meta["channel_visible"][i]))
            if "deskew_ns" in meta and i < len(meta["deskew_ns"]):
                self.ch_deskew_widgets[i].setValue(float(meta["deskew_ns"][i]))
        self._apply_channel_table()
        self._on_capture_ok(res)
        self.statusBar().showMessage(f"Loaded offline session from {os.path.basename(path)}")

    def _load_demo_session(self):
        for fname in ("blind_p1_rle.la16.npz", "esp32_rle_full.la16.npz"):
            cand = os.path.join(CAPTURES_DIR, fname)
            if os.path.isfile(cand):
                try:
                    res, _ = load_session(cand)
                    self._on_capture_ok(res)
                    self.statusBar().showMessage(f"Loaded demo capture {fname} — click Auto Identify (Ctrl+I) to scan")
                    return
                except Exception:
                    break
        self._load_session()

    # --- Channel Manager & Config JSON ---
    def _apply_channel_table(self):
        for i in range(16):
            self.ch_visible[i] = self.ch_chk_widgets[i].isChecked()
            name = self.ch_name_widgets[i].text().strip() or f"CH{i}"
            self.ch_names[i] = name
            self.ch_deskew_ns[i] = float(self.ch_deskew_widgets[i].value())
            self.cb_trig_ch.setItemText(i, f"CH{i} ({name})" if name != f"CH{i}" else f"CH{i}")
            self.cb_skew_ref.setItemText(i, f"CH{i} ({name})" if name != f"CH{i}" else f"CH{i}")
            self.cb_dec_a.setItemText(i, f"CH{i}: {name}" if name != f"CH{i}" else f"CH{i}")
            self.cb_dec_b.setItemText(i, f"CH{i}: {name}" if name != f"CH{i}" else f"CH{i}")
            self.cb_dec_c.setItemText(i + 1, f"CH{i}: {name}" if name != f"CH{i}" else f"CH{i}")
            self.cb_dec_d.setItemText(i + 1, f"CH{i}: {name}" if name != f"CH{i}" else f"CH{i}")
        self._rebuild_y_axis()
        if self.last_capture is not None:
            self._render_waveform(self.last_capture)
            self._update_metrics(self.last_capture)
        self.statusBar().showMessage("Applied channel names, visibility, and deskew")

    def _show_all_channels(self):
        self.btn_active_only.setChecked(False)
        for i in range(16):
            self.ch_chk_widgets[i].setChecked(True)
        self._apply_channel_table()

    def _reset_channel_defaults(self):
        self.btn_active_only.setChecked(False)
        for i in range(16):
            self.ch_chk_widgets[i].setChecked(True)
            self.ch_name_widgets[i].setText(f"CH{i}")
            self.ch_deskew_widgets[i].setValue(0.0)
        self._apply_channel_table()

    def _load_esp32_preset(self):
        preset = [
            "UART_TX", "SPI_SCLK", "SPI_MOSI", "SPI_CS",
            "I2C_SCL", "I2C_SDA", "SKEW_0", "SKEW_1",
            "SKEW_2", "SKEW_3", "SKEW_4", "SKEW_5",
            "CNT_0", "CNT_1", "CNT_2", "CNT_3",
        ]
        for i, nm in enumerate(preset):
            self.ch_name_widgets[i].setText(nm)
            self.ch_chk_widgets[i].setChecked(True)
        self._apply_channel_table()

    def _save_config_dialog(self):
        self._apply_channel_table()
        path, _ = QFileDialog.getSaveFileName(self, "Save Channel Config", DEFAULT_CONFIG_PATH, "JSON (*.json)")
        if not path:
            return
        cfg = {
            "names": self.ch_names,
            "visible": self.ch_visible,
            "deskew_ns": self.ch_deskew_ns,
        }
        with open(path, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
        self.statusBar().showMessage(f"Saved channel config to {path}")

    def _load_config_dialog(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load Channel Config", DEFAULT_CONFIG_PATH, "JSON (*.json)")
        if path:
            self._load_config_silent(path)

    def _load_config_silent(self, path: str):
        if not os.path.exists(path):
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                cfg = json.load(f)
            for i in range(16):
                if "names" in cfg and i < len(cfg["names"]):
                    self.ch_name_widgets[i].setText(str(cfg["names"][i]))
                if "visible" in cfg and i < len(cfg["visible"]):
                    self.ch_chk_widgets[i].setChecked(bool(cfg["visible"][i]))
                if "deskew_ns" in cfg and i < len(cfg["deskew_ns"]):
                    self.ch_deskew_widgets[i].setValue(float(cfg["deskew_ns"][i]))
            self._apply_channel_table()
        except Exception:
            pass

    def closeEvent(self, event):
        self.auto_timer.stop()
        if self._cancel_event is not None:
            self._cancel_event.set()
        if self.worker is not None and self.worker.isRunning():
            self.worker.wait(1500)
        if self.ai_worker is not None and self.ai_worker.isRunning():
            self.ai_worker.wait(1500)
        if self.client is not None:
            try:
                self.client.close()
            except Exception:
                pass
            self.client = None
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    win = LogicAnalyzerWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
