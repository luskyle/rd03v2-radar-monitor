#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Rd-03_V2 millimeter-wave radar desktop monitor (PySide6).

Usage:
    python3 radar_monitor.py [--port /dev/ttyUSB0] [--smoke]
"""

import glob
import math
import os
import queue
import select
import struct
import sys
import termios
import time
from collections import deque

from PySide6.QtCore import QPointF, QRectF, Qt, QThread, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QLinearGradient, QPainter, QPainterPath, QPen

from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from radar_analytics import RadarAnalytics

SYNC_HDR = b"\xfd\xfc\xfb\xfa"
SYNC_TAIL = b"\x04\x03\x02\x01"
REPORT_HDR = b"\xf4\xf3\xf2\xf1"
REPORT_TAIL = b"\xf8\xf7\xf6\xf5"

PARAM_IDS = [0x0000, 0x0001, 0x0004, 0x0005]
PARAM_IDS += [0x0010 + i for i in range(16)]
PARAM_IDS += [0x0020 + i for i in range(16)]
PARAM_IDS += [0x0030 + i for i in range(16)]


def make_frame(body: bytes) -> bytes:
    return SYNC_HDR + struct.pack("<H", len(body)) + body + SYNC_TAIL


FRAME_OPEN = make_frame(b"\xff\x00\x01\x00")
FRAME_CLOSE = make_frame(b"\xfe\x00")
FRAME_VERSION = make_frame(b"\x00\x00")


def frame_read_param(pid: int) -> bytes:
    return make_frame(b"\x08\x00" + struct.pack("<H", pid))


def frame_write_param(pid: int, value: int) -> bytes:
    return make_frame(b"\x07\x00" + struct.pack("<HI", pid, value))


FRAME_SAVE = make_frame(b"\xfd\x00")


def frame_set_mode(report: bool) -> bytes:
    # 0x0012 系统参数: 参数 ID 0x0000; 值 0x04 = 上报模式 / 0x64 = 运行模式
    value = 0x04 if report else 0x64
    return make_frame(b"\x12\x00" + struct.pack("<HI", 0x0000, value))


def list_ports():
    ports = sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))
    return ports if ports else ["/dev/ttyUSB0"]


class SerialWorker(QThread):
    distanceSample = Signal(float, int)
    reportFrame = Signal(object)          # {"result": int, "dist": int, "energies": [32 int]}
    log = Signal(str)
    connectionChanged = Signal(bool, str)
    deviceInfo = Signal(object)
    paramsUpdated = Signal(object)
    reportModeChanged = Signal(bool)

    def __init__(self, port: str, parent=None):
        super().__init__(parent)
        self.port = port
        self.fd = None
        self._stop = False
        self._requests = queue.Queue()
        self._buf = bytearray()
        self.report_mode = False

    def request(self, name: str):
        self._requests.put(name)

    def stop(self):
        self._stop = True

    def _open_port(self):
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE | termios.PARODD)
        attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        return fd

    def _write(self, data: bytes):
        try:
            os.write(self.fd, data)
        except OSError as exc:
            self.log.emit(f"串口写入失败: {exc}")

    def _flush(self):
        try:
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except termios.error:
            pass
        self._buf.clear()
        while True:
            try:
                if not os.read(self.fd, 4096):
                    break
            except BlockingIOError:
                break

    def _wait_frame(self, timeout: float, want_cmd=None):
        deadline = time.monotonic() + timeout
        while True:
            if self._stop:
                return None
            buf = self._buf
            idx = buf.find(SYNC_HDR)
            if idx > 0:
                del buf[:idx]
                idx = 0
            if idx == 0 and len(buf) >= 6:
                length = int.from_bytes(bytes(buf[4:6]), "little")
                total = 6 + length + 4
                if len(buf) >= total:
                    frame = bytes(buf[:total])
                    del buf[:total]
                    body = frame[6:-4]
                    if want_cmd is None or (
                        len(body) >= 2 and body[0] == want_cmd and body[1] == 0x01
                    ):
                        return frame
                    continue
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            r, _, _ = select.select([self.fd], [], [], min(remaining, 0.05))
            if r:
                try:
                    data = os.read(self.fd, 4096)
                except BlockingIOError:
                    data = b""
                if data:
                    self._buf.extend(data)

    def _enter_cmd(self) -> bool:
        self._flush()
        self._write(FRAME_OPEN)
        time.sleep(0.12)
        self._flush()
        self._write(FRAME_OPEN)
        ack = self._wait_frame(1.0, want_cmd=0xFF)
        if self._stop or ack is None:
            self.log.emit("进入命令模式失败：无响应")
            return False
        body = ack[6:-4]
        if len(body) < 8 or int.from_bytes(body[2:4], "little") != 0:
            self.log.emit(f"进入命令模式失败: {ack.hex(' ')}")
            return False
        return True

    def _exit_cmd(self):
        self._write(FRAME_CLOSE)
        self._wait_frame(0.5, want_cmd=0xFE)

    def _set_report_mode(self, on: bool) -> bool:
        if not self._enter_cmd():
            return False
        self._write(frame_set_mode(on))
        ack = self._wait_frame(0.5, want_cmd=0x12)
        ok = ack is not None and len(ack) >= 10 and int.from_bytes(ack[8:10], "little") == 0
        self._exit_cmd()
        if ok:
            self.report_mode = on
            self.reportModeChanged.emit(on)
            self.log.emit("已切换到上报模式（32 门能量）" if on else "已切换到运行模式（distance 文本流）")
        else:
            self.log.emit("切换模式失败")
        return ok

    def _write_params(self, values: dict, save: bool) -> bool:
        if not self._enter_cmd():
            return False
        ok = True
        for pid, val in values.items():
            self._write(frame_write_param(pid, val))
            ack = self._wait_frame(0.5, want_cmd=0x07)
            if ack is None or len(ack) < 10 or int.from_bytes(ack[8:10], "little") != 0:
                ok = False
                self.log.emit(f"写参数 {pid:#06x}={val} 失败")
        if ok and save:
            self._write(FRAME_SAVE)
            ack = self._wait_frame(0.5, want_cmd=0xFD)
            if ack is None or len(ack) < 10 or int.from_bytes(ack[8:10], "little") != 0:
                ok = False
                self.log.emit("保存到 Flash 失败")
        self._exit_cmd()
        if ok:
            self.log.emit("参数已写入" + ("并保存" if save else "（未保存到 Flash）"))
        return ok

    def _query_all(self):
        self._flush()
        self._write(FRAME_OPEN)
        time.sleep(0.12)
        self._flush()
        self._write(FRAME_OPEN)
        ack = self._wait_frame(1.0, want_cmd=0xFF)
        if self._stop or ack is None:
            self.log.emit("进入命令模式失败：无响应")
            return
        body = ack[6:-4]
        if len(body) < 8 or int.from_bytes(body[2:4], "little") != 0:
            self.log.emit(f"进入命令模式失败: {ack.hex(' ')}")
            return
        info = {
            "protocol": int.from_bytes(body[4:6], "little"),
            "buffer": int.from_bytes(body[6:8], "little"),
        }

        self._write(FRAME_VERSION)
        fr = self._wait_frame(1.0, want_cmd=0x00)
        if self._stop:
            return
        version = "?"
        if fr is not None:
            b = fr[6:-4]
            if len(b) >= 6:
                n = int.from_bytes(b[4:6], "little")
                version = b[6:6 + n].decode("ascii", "replace")
        info["version"] = version

        params = {}
        batch = 8
        for i in range(0, len(PARAM_IDS), batch):
            if self._stop:
                return
            chunk = PARAM_IDS[i:i + batch]
            self._write(b"".join(frame_read_param(pid) for pid in chunk))
            got = 0
            deadline = time.monotonic() + 1.0
            while got < len(chunk) and not self._stop:
                fr = self._wait_frame(deadline - time.monotonic(), want_cmd=0x08)
                if fr is None:
                    break
                b = fr[6:-4]
                if len(b) < 8:
                    continue
                if int.from_bytes(b[2:4], "little") == 0:
                    params[chunk[got]] = int.from_bytes(b[4:8], "little")
                got += 1
            if got < len(chunk):
                self.log.emit(f"参数块 {i // batch} 只收到 {got}/{len(chunk)} 个响应")
        if self._stop:
            return

        self._write(make_frame(b"\x0a\x00"))
        fr = self._wait_frame(0.4, want_cmd=0x0A)
        if self._stop:
            return
        if fr is not None and len(fr) >= 16:
            b = fr[6:-4]
            if len(b) >= 6:
                params["auto_progress"] = int.from_bytes(b[4:6], "little")

        self._write(make_frame(b"\x14\x00"))
        fr = self._wait_frame(0.4, want_cmd=0x14)
        if self._stop:
            return
        if fr is not None and len(fr) >= 18:
            b = fr[6:-4]
            if len(b) >= 6:
                params["interference_status"] = int.from_bytes(b[2:4], "little")
                params["interference_gates"] = int.from_bytes(b[4:6], "little")

        self._write(FRAME_CLOSE)
        self._wait_frame(0.5, want_cmd=0xFE)

        if self._stop:
            return
        self.deviceInfo.emit(info)
        self.paramsUpdated.emit(params)
        self.log.emit(f"参数读取完成：固件 {version}")

    def run(self):
        try:
            self.fd = self._open_port()
        except OSError as exc:
            self.connectionChanged.emit(False, f"打开 {self.port} 失败: {exc}")
            return
        self.connectionChanged.emit(True, f"已连接 {self.port} · 115200 8N1")
        try:
            while not self._stop:
                try:
                    r, _, _ = select.select([self.fd], [], [], 0.05)
                except (OSError, ValueError):
                    break
                if r:
                    try:
                        data = os.read(self.fd, 4096)
                    except BlockingIOError:
                        data = b""
                    if data:
                        self._feed(data)
                while True:
                    try:
                        req = self._requests.get_nowait()
                    except queue.Empty:
                        break
                    if req == "query":
                        self._query_all()
                    elif req == "report_on":
                        self._set_report_mode(True)
                    elif req == "report_off":
                        self._set_report_mode(False)
                    elif isinstance(req, tuple) and req[0] == "write":
                        self._write_params(req[1], req[2])
                    elif req == "requery":
                        self._query_all()
        finally:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
                self.fd = None
            if not self._stop:
                self.connectionChanged.emit(False, "连接已断开")

    def _feed(self, data: bytes):
        self._buf.extend(data)
        buf = self._buf
        while True:
            ridx = buf.find(REPORT_HDR)
            if ridx == 0 and len(buf) >= 6:
                dlen = int.from_bytes(bytes(buf[4:6]), "little")
                total = 6 + dlen + 4
                if len(buf) < total:
                    return
                frame = bytes(buf[:total])
                del buf[:total]
                body = frame[6:-4]
                if len(body) >= 131 and frame[-4:] == REPORT_TAIL:
                    self.reportFrame.emit({
                        "result": body[0],
                        "dist": int.from_bytes(body[1:3], "little"),
                        "energies": list(struct.unpack("<32I", body[3:131])),
                    })
                continue
            if ridx > 0:
                part = bytes(buf[:ridx])
                del buf[:ridx]
                self._consume_text(part)
                continue
            idx = buf.find(SYNC_HDR)
            if idx == 0:
                if len(buf) < 6:
                    return
                length = int.from_bytes(bytes(buf[4:6]), "little")
                total = 6 + length + 4
                if len(buf) < total:
                    return
                del buf[:total]
                continue
            if idx > 0:
                part = bytes(buf[:idx])
                del buf[:idx]
                self._consume_text(part)
                continue
            while True:
                nl = buf.find(b"\n")
                if nl < 0:
                    break
                raw = bytes(buf[:nl])
                del buf[:nl + 1]
                self._handle_line(raw)
            if len(buf) > 4096:
                del buf[:-512]
            return

    def _consume_text(self, part: bytes):
        for chunk in part.split(b"\n"):
            chunk = chunk.strip()
            if chunk:
                self._handle_line(chunk)

    def _handle_line(self, raw: bytes):
        text = raw.decode("ascii", "replace").strip()
        if not text:
            return
        if text.startswith("distance:"):
            try:
                cm = int(text.split(":", 1)[1])
            except ValueError:
                return
            self.distanceSample.emit(time.time(), cm)
        else:
            self.log.emit(f"设备: {text}")


class DistanceChart(QWidget):
    def __init__(self, window_s=60.0, parent=None):
        super().__init__(parent)
        self.window_s = window_s
        self.samples = []
        self.max_cm = None
        self._now = time.time()
        self.setMinimumHeight(300)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(33)

    def _tick(self):
        self._now = time.time()
        self.update()

    def add_sample(self, t, cm):
        self.samples.append((t, cm))
        cutoff = t - self.window_s - 2.0
        drop = 0
        while drop < len(self.samples) and self.samples[drop][0] < cutoff:
            drop += 1
        if drop:
            del self.samples[:drop]
        self.update()

    def clear(self):
        self.samples.clear()
        self.update()

    def stop(self):
        self._timer.stop()

    def set_max_distance(self, cm):
        self.max_cm = cm
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = self.width(), self.height()

        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#0f1622"))
        painter.drawRoundedRect(self.rect(), 14, 14)

        left, right, top, bottom = 64.0, 22.0, 30.0, 34.0
        plot = QRectF(left, top, max(10.0, w - left - right), max(10.0, h - top - bottom))

        now = self._now
        t_min = now - self.window_s
        visible = [(t, cm) for (t, cm) in self.samples if t >= t_min - 0.5]

        if visible:
            ymin = min(v for _, v in visible)
            ymax = max(v for _, v in visible)
        else:
            ymin, ymax = 0.0, 200.0
        pad = max(12.0, (ymax - ymin) * 0.18)
        lo = max(0.0, ymin - pad)
        hi = ymax + pad
        if hi - lo < 50.0:
            hi = lo + 50.0

        grid_pen = QPen(QColor(38, 52, 70, 150))
        grid_pen.setWidthF(1.0)
        text_color = QColor("#6c7d94")
        axis_font = QFont(self.font())
        axis_font.setPointSize(8)
        painter.setFont(axis_font)

        rows = 4
        for i in range(rows + 1):
            frac = i / rows
            y = plot.bottom() - frac * plot.height()
            painter.setPen(grid_pen)
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            painter.setPen(text_color)
            painter.drawText(QRectF(0, y - 9, left - 10, 18),
                             int(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter),
                             f"{(lo + frac * (hi - lo)) / 100.0:.1f} m")

        cols = 4
        for i in range(cols + 1):
            frac = i / cols
            x = plot.left() + frac * plot.width()
            painter.setPen(grid_pen)
            painter.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()))
            label = "现在" if i == cols else f"{self.window_s * (frac - 1):.0f}s"
            painter.setPen(text_color)
            painter.drawText(QRectF(x - 30, plot.bottom() + 6, 60, 16),
                             int(Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop),
                             label)

        if self.max_cm and lo <= self.max_cm <= hi:
            y = plot.bottom() - (self.max_cm - lo) / (hi - lo) * plot.height()
            pen = QPen(QColor(251, 146, 60, 150))
            pen.setStyle(Qt.PenStyle.DashLine)
            pen.setWidthF(1.0)
            painter.setPen(pen)
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            painter.setPen(QColor("#fb923c"))
            painter.drawText(QRectF(plot.right() - 130, y - 18, 126, 16),
                             int(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter),
                             f"最大门限 {self.max_cm / 100.0:.1f} m")

        if not visible:
            empty_font = QFont(self.font())
            empty_font.setPointSize(11)
            painter.setFont(empty_font)
            painter.setPen(QColor("#56667d"))
            painter.drawText(plot, int(Qt.AlignmentFlag.AlignCenter), "等待雷达数据 ...")
            return

        pts = []
        for t, cm in visible:
            x = plot.right() - (now - t) / self.window_s * plot.width()
            if x < plot.left() - 2:
                continue
            y = plot.bottom() - (cm - lo) / (hi - lo) * plot.height()
            pts.append(QPointF(x, y))
        if not pts:
            return

        path = QPainterPath()
        path.moveTo(pts[0])
        n = len(pts)
        for i in range(n - 1):
            p0 = pts[i - 1] if i > 0 else pts[i]
            p1 = pts[i]
            p2 = pts[i + 1]
            p3 = pts[i + 2] if i + 2 < n else pts[i + 1]
            c1 = QPointF(p1.x() + (p2.x() - p0.x()) / 6.0, p1.y() + (p2.y() - p0.y()) / 6.0)
            c2 = QPointF(p2.x() - (p3.x() - p1.x()) / 6.0, p2.y() - (p3.y() - p1.y()) / 6.0)
            path.cubicTo(c1, c2, p2)

        painter.save()
        painter.setClipRect(plot)
        fill = QPainterPath(path)
        fill.lineTo(pts[-1].x(), plot.bottom())
        fill.lineTo(pts[0].x(), plot.bottom())
        fill.closeSubpath()
        grad = QLinearGradient(0, plot.top(), 0, plot.bottom())
        grad.setColorAt(0.0, QColor(94, 234, 212, 110))
        grad.setColorAt(1.0, QColor(94, 234, 212, 4))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(grad)
        painter.drawPath(fill)

        pen = QPen(QColor("#5eead4"))
        pen.setWidthF(2.6)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawPath(path)
        painter.restore()

        last = pts[-1]
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(94, 234, 212, 60))
        painter.drawEllipse(last, 10.0, 10.0)
        painter.setBrush(QColor("#5eead4"))
        painter.drawEllipse(last, 4.5, 4.5)
        painter.setBrush(QColor("#eafffb"))
        painter.drawEllipse(last, 1.8, 1.8)


class ThresholdBars(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.motion = None
        self.micro = None
        self.setMinimumHeight(150)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def set_data(self, motion, micro):
        self.motion = motion
        self.micro = micro
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = self.width(), self.height()
        left, right, top, bottom = 34.0, 8.0, 8.0, 22.0
        plot = QRectF(left, top, max(10.0, w - left - right), max(10.0, h - top - bottom))

        font = QFont(self.font())
        font.setPointSize(7)
        painter.setFont(font)

        if not self.motion and not self.micro:
            painter.setPen(QColor("#56667d"))
            painter.drawText(plot, int(Qt.AlignmentFlag.AlignCenter), "读取参数后显示")
            return

        def to_db(v):
            return 10.0 * math.log10(v) if v and v > 0 else 0.0

        motion_db = [to_db(v) for v in (self.motion or [])]
        micro_db = [to_db(v) for v in (self.micro or [])]
        vmax = max([*motion_db, *micro_db, 40.0])
        vmax = math.ceil(vmax / 10.0) * 10.0

        for i in range(3):
            y = plot.bottom() - (i / 2.0) * plot.height()
            painter.setPen(QColor(38, 52, 70, 150))
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            painter.setPen(QColor("#6c7d94"))
            painter.drawText(QRectF(0, y - 8, left - 6, 16),
                             int(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter),
                             f"{vmax * i / 2.0:.0f}")

        n = max(len(motion_db), len(micro_db))
        if n == 0:
            return
        group_w = plot.width() / n
        for i in range(n):
            x0 = plot.left() + i * group_w
            for j, series in enumerate((motion_db, micro_db)):
                if i >= len(series):
                    continue
                val = series[i]
                bw = max(2.0, group_w * 0.30)
                bx = x0 + group_w * 0.5 - bw + j * (bw + 1.0) - 0.5
                bh = (val / vmax) * plot.height() if vmax else 0.0
                painter.setPen(Qt.PenStyle.NoPen)
                painter.setBrush(QColor("#5eead4") if j == 0 else QColor("#a78bfa"))
                painter.drawRoundedRect(QRectF(bx, plot.bottom() - bh, bw, bh), 1.5, 1.5)
            if i % 2 == 0:
                painter.setPen(QColor("#6c7d94"))
                painter.drawText(QRectF(x0, plot.bottom() + 3, group_w, 14),
                                 int(Qt.AlignmentFlag.AlignHCenter), str(i))


class EnergyChart(QWidget):
    """上报模式 32 个距离门的能量曲线（dB），0.1 m / 门，覆盖 0~3.2 m。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.energies = None      # list[32] raw
        self.dist_cm = 0
        self.setMinimumHeight(190)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def set_data(self, energies, dist_cm=0):
        self.energies = energies
        self.dist_cm = dist_cm
        self.update()

    def clear(self):
        self.energies = None
        self.dist_cm = 0
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = self.width(), self.height()

        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#0f1622"))
        painter.drawRoundedRect(self.rect(), 12, 12)

        left, right, top, bottom = 46.0, 14.0, 16.0, 26.0
        plot = QRectF(left, top, max(10.0, w - left - right), max(10.0, h - top - bottom))
        axis_font = QFont(self.font())
        axis_font.setPointSize(8)
        painter.setFont(axis_font)

        if not self.energies:
            painter.setPen(QColor("#56667d"))
            painter.drawText(plot, int(Qt.AlignmentFlag.AlignCenter),
                             "切换到「上报模式」后显示 32 个距离门的能量")
            return

        db = [10.0 * math.log10(v) if v > 0 else 0.0 for v in self.energies]
        vmax = max([*db, 30.0])
        vmax = math.ceil(vmax / 10.0) * 10.0

        for i in range(3):
            y = plot.bottom() - (i / 2.0) * plot.height()
            painter.setPen(QColor(38, 52, 70, 150))
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            painter.setPen(QColor("#6c7d94"))
            painter.drawText(QRectF(0, y - 8, left - 6, 16),
                             int(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter),
                             f"{vmax * i / 2.0:.0f}")

        n = len(db)
        step = plot.width() / n
        bar_w = max(2.0, step * 0.72)
        peak = max(range(n), key=lambda i: db[i])
        for i, v in enumerate(db):
            x = plot.left() + i * step + (step - bar_w) / 2.0
            bh = (v / vmax) * plot.height() if vmax else 0.0
            color = QColor("#fb923c") if i == peak else (
                QColor("#5eead4") if v >= vmax * 0.35 else QColor("#2f4a5f"))
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(color)
            painter.drawRoundedRect(QRectF(x, plot.bottom() - bh, bar_w, bh), 1.2, 1.2)
            if i % 4 == 0:
                painter.setPen(QColor("#6c7d94"))
                painter.drawText(QRectF(x - 8, plot.bottom() + 4, step * 4, 14),
                                 int(Qt.AlignmentFlag.AlignLeft), f"{i * 0.1:.1f}")

        if 0 < self.dist_cm < 320:
            gx = plot.left() + (self.dist_cm / 10.0) / n * plot.width()
            pen = QPen(QColor(251, 146, 60, 200))
            pen.setStyle(Qt.PenStyle.DashLine)
            pen.setWidthF(1.2)
            painter.setPen(pen)
            painter.drawLine(QPointF(gx, plot.top()), QPointF(gx, plot.bottom()))

        painter.setPen(QColor("#fb923c"))
        painter.drawText(QRectF(plot.left(), 0, plot.width(), 16),
                         int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter),
                         f"峰值 gate{peak} = {peak * 0.1:.1f} m · {db[peak]:.1f} dB · 上报距离 {self.dist_cm} cm")

        painter.setPen(QColor("#6c7d94"))
        painter.drawText(QRectF(plot.right() - 120, top - 2, 120, 14),
                         int(Qt.AlignmentFlag.AlignRight), "m")


class AnalyticsPanel(QWidget):
    """场景分析展示：存在/驻留/区域/越线/趋势/活跃度。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.state = None
        self.events = []
        self.setMinimumHeight(210)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)

    def set_state(self, state, events):
        self.state = state
        self.events = events
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = self.width(), self.height()
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#0f1622"))
        painter.drawRoundedRect(self.rect(), 12, 12)

        if self.state is None:
            painter.setPen(QColor("#56667d"))
            painter.drawText(self.rect(), int(Qt.AlignmentFlag.AlignCenter), "等待数据 ...")
            return

        st = self.state
        font = QFont(self.font())
        font.setPointSize(9)
        painter.setFont(font)
        pad = 12
        y = pad + 6

        def row(label, value, color="#e6edf6"):
            nonlocal y
            painter.setPen(QColor("#7b8da5"))
            painter.drawText(QRectF(pad, y, 78, 18),
                             int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter), label)
            painter.setPen(QColor(color))
            painter.drawText(QRectF(pad + 82, y, w - pad * 2 - 82, 18),
                             int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter), value)
            y += 20

        pres = "有人" if st.present else "无人"
        row("状态", f"{pres} · 驻留 {st.dwell_s:.1f} s · 无人 {st.absent_s:.1f} s · 累计 {st.episodes} 次",
            "#6ee7b7" if st.present else "#94a3b8")
        row("趋势", f"{st.trend}  ({st.slope_cms:+.0f} cm/s)"
            + ("  · 活跃" if st.active else "  · 静止"),
            "#fbbf24" if st.trend == "靠近" else ("#60a5fa" if st.trend == "远离" else "#e6edf6"))
        row("区域", f"门内 {st.zone_entries} 次 · 离开 {st.zone_exits} 次" +
            ("  · 在区域内" if st.in_zone else ""), "#6ee7b7" if st.in_zone else "#e6edf6")
        row("越线", f"向远 {st.cross_in} 次 · 向近 {st.cross_out} 次")
        row("统计", f"均 {st.avg_cm:.0f} · 最小 {st.min_cm} · 最大 {st.max_cm} cm · 最长驻留 {st.max_dwell_s:.1f} s")

        if self.events:
            painter.setPen(QColor("#7b8da5"))
            painter.drawText(QRectF(pad, y, w - pad * 2, 16),
                             int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter), "最近事件")
            y += 18
            for ev in self.events[-3:]:
                painter.setPen(QColor("#9fb2c8"))
                painter.drawText(QRectF(pad, y, w - pad * 2, 16),
                                 int(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter),
                                 f"{time.strftime('%H:%M:%S', time.localtime(ev.t))}  {ev.text}")
                y += 17


class MainWindow(QMainWindow):
    def __init__(self, initial_port=None, smoke=False):
        super().__init__()
        self.setWindowTitle("Rd-03_V2 雷达监控")
        self.resize(1240, 900)
        self.worker = None
        self.smoke = smoke
        self._recent = deque()
        self._rate_times = deque()
        self.analytics = RadarAnalytics()
        self._last_params = {}
        self._build_ui(initial_port)
        self._rate_timer = QTimer(self)
        self._rate_timer.timeout.connect(self._update_rate)
        self._rate_timer.start(1000)

    def _build_ui(self, initial_port):
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(18, 14, 18, 14)
        outer.setSpacing(12)

        header = QHBoxLayout()
        header.setSpacing(10)
        title_box = QVBoxLayout()
        title_box.setSpacing(0)
        title = QLabel("Rd-03_V2 雷达监控")
        title.setObjectName("appTitle")
        subtitle = QLabel("24 GHz 毫米波 · UART 115200 8N1")
        subtitle.setObjectName("appSub")
        title_box.addWidget(title)
        title_box.addWidget(subtitle)
        header.addLayout(title_box)
        header.addStretch(1)

        self.port_combo = QComboBox()
        self.port_combo.addItems(list_ports())
        if initial_port:
            idx = self.port_combo.findText(initial_port)
            if idx < 0:
                self.port_combo.addItem(initial_port)
                idx = self.port_combo.findText(initial_port)
            self.port_combo.setCurrentIndex(idx)
        self.refresh_btn = QPushButton("↻")
        self.refresh_btn.setFixedWidth(38)
        self.refresh_btn.clicked.connect(self._refresh_ports)
        self.query_btn = QPushButton("读取参数")
        self.query_btn.clicked.connect(self._request_params)
        self.query_btn.setEnabled(False)
        self.mode_btn = QPushButton("上报模式")
        self.mode_btn.setCheckable(True)
        self.mode_btn.setEnabled(False)
        self.mode_btn.clicked.connect(self._toggle_report_mode)
        self.connect_btn = QPushButton("连接")
        self.connect_btn.setObjectName("primary")
        self.connect_btn.clicked.connect(self._toggle_connection)
        self.status_dot = QLabel("●")
        self.status_dot.setStyleSheet("color: #64748b; font-size: 15px;")
        self.status_label = QLabel("未连接")
        self.status_label.setStyleSheet("color: #94a3b8;")
        header.addWidget(self.port_combo)
        header.addWidget(self.refresh_btn)
        header.addWidget(self.query_btn)
        header.addWidget(self.mode_btn)
        header.addWidget(self.connect_btn)
        header.addSpacing(6)
        header.addWidget(self.status_dot)
        header.addWidget(self.status_label)
        outer.addLayout(header)

        body = QHBoxLayout()
        body.setSpacing(12)
        left = QVBoxLayout()
        left.setSpacing(12)
        body.addLayout(left, 1)

        dist_card, dist_lay = self._make_card("实时距离")
        value_row = QHBoxLayout()
        value_row.setSpacing(8)
        self.big_value = QLabel("--.--")
        self.big_value.setObjectName("bigValue")
        unit = QLabel("m")
        unit.setObjectName("unitLabel")
        value_row.addWidget(self.big_value)
        value_row.addWidget(unit, 0, Qt.AlignmentFlag.AlignBottom)
        value_row.addSpacing(18)
        self.dist_cm_label = QLabel("等待数据")
        self.dist_cm_label.setObjectName("statLabel")
        value_row.addWidget(self.dist_cm_label, 0, Qt.AlignmentFlag.AlignBottom)
        value_row.addStretch(1)
        pill = QFrame()
        pill.setObjectName("pill")
        pill_lay = QHBoxLayout(pill)
        pill_lay.setContentsMargins(10, 4, 12, 4)
        pill_lay.setSpacing(6)
        self.presence_dot = QLabel("●")
        self.presence_dot.setStyleSheet("color: #64748b;")
        self.presence_label = QLabel("等待数据")
        self.presence_label.setStyleSheet("color: #94a3b8;")
        pill_lay.addWidget(self.presence_dot)
        pill_lay.addWidget(self.presence_label)
        value_row.addWidget(pill, 0, Qt.AlignmentFlag.AlignVCenter)
        dist_lay.addLayout(value_row)

        self.stats_label = QLabel("—")
        self.stats_label.setObjectName("statLabel")
        dist_lay.addWidget(self.stats_label)
        left.addWidget(dist_card)

        chart_card, chart_lay = self._make_card("距离曲线 · 最近 60 秒")
        self.chart = DistanceChart(60.0)
        chart_lay.addWidget(self.chart)
        left.addWidget(chart_card, 1)

        energy_card, energy_lay = self._make_card("距离门能量（上报模式 · 32 门 · 0.1 m/门）")
        self.energy_chart = EnergyChart()
        energy_lay.addWidget(self.energy_chart)
        left.addWidget(energy_card)

        analytics_card, analytics_lay = self._make_card("场景分析（存在 / 驻留 / 区域 / 越线 / 趋势）")
        self.analytics_panel = AnalyticsPanel()
        analytics_lay.addWidget(self.analytics_panel)
        left.addWidget(analytics_card)

        right_wrap = QWidget()
        right_wrap.setFixedWidth(340)
        right = QVBoxLayout(right_wrap)
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(12)
        body.addWidget(right_wrap)

        info_card, info_lay = self._make_card("设备信息")
        info_grid = QGridLayout()
        info_grid.setHorizontalSpacing(8)
        info_grid.setVerticalSpacing(6)
        info_grid.setColumnStretch(1, 1)
        self.lbl_version = self._kv(info_grid, 0, "固件版本")
        self.lbl_proto = self._kv(info_grid, 1, "协议版本")
        self.lbl_buffer = self._kv(info_grid, 2, "通讯缓冲")
        self.lbl_rate = self._kv(info_grid, 3, "数据速率")
        info_lay.addLayout(info_grid)
        right.addWidget(info_card)

        param_card, param_lay = self._make_card("探测参数")
        param_grid = QGridLayout()
        param_grid.setHorizontalSpacing(8)
        param_grid.setVerticalSpacing(6)
        param_grid.setColumnStretch(1, 1)
        self.lbl_min_gate = self._kv(param_grid, 0, "最小距离门")
        self.lbl_max_gate = self._kv(param_grid, 1, "最大距离门")
        self.lbl_delay = self._kv(param_grid, 2, "目标消失延迟")
        self.lbl_interference = self._kv(param_grid, 3, "电源干扰")
        self.lbl_auto = self._kv(param_grid, 4, "自动门限进度")
        param_lay.addLayout(param_grid)
        right.addWidget(param_card)

        edit_card, edit_lay = self._make_card("快速调参（写入 0x0007）")
        edit_grid = QGridLayout()
        edit_grid.setHorizontalSpacing(6)
        edit_grid.setVerticalSpacing(6)
        self.edit_min = QLineEdit()
        self.edit_max = QLineEdit()
        self.edit_delay = QLineEdit()
        for le, hint in ((self.edit_min, "0–105"), (self.edit_max, "0–105"), (self.edit_delay, "秒")):
            le.setPlaceholderText(hint)
            le.setMaximumWidth(72)
        edit_grid.addWidget(self._edit_label("最小门"), 0, 0)
        edit_grid.addWidget(self.edit_min, 0, 1)
        edit_grid.addWidget(self._edit_label("最大门"), 0, 2)
        edit_grid.addWidget(self.edit_max, 0, 3)
        edit_grid.addWidget(self._edit_label("消失延迟"), 1, 0)
        edit_grid.addWidget(self.edit_delay, 1, 1)
        self.apply_btn = QPushButton("写入")
        self.apply_btn.setEnabled(False)
        self.apply_btn.clicked.connect(lambda: self._apply_params(save=False))
        self.save_btn = QPushButton("写入并保存")
        self.save_btn.setEnabled(False)
        self.save_btn.clicked.connect(lambda: self._apply_params(save=True))
        edit_grid.addWidget(self.apply_btn, 1, 2)
        edit_grid.addWidget(self.save_btn, 1, 3)
        edit_lay.addLayout(edit_grid)
        right.addWidget(edit_card)

        thr_card, thr_lay = self._make_card("门限分布 (dB)")
        legend = QHBoxLayout()
        legend.setSpacing(14)
        legend.addWidget(self._legend("#5eead4", "运动触发"))
        legend.addWidget(self._legend("#a78bfa", "微动/静止"))
        legend.addStretch(1)
        thr_lay.addLayout(legend)
        self.bars = ThresholdBars()
        thr_lay.addWidget(self.bars)
        right.addWidget(thr_card)
        right.addStretch(1)

        log_card, log_lay = self._make_card("日志")
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(300)
        self.log_view.setFixedHeight(96)
        log_lay.addWidget(self.log_view)
        outer.addLayout(body)
        outer.addWidget(log_card)

        self.setStyleSheet(
            """
            QMainWindow, QWidget#root { background-color: #0a0f17; }
            QLabel { color: #e6edf6; }
            QLabel#appTitle { font-size: 20px; font-weight: 700; color: #f0f6ff; }
            QLabel#appSub { font-size: 11px; color: #6c7d94; }
            QLabel#cardTitle { font-size: 11px; font-weight: 700; color: #7b8da5; }
            QFrame#card { background-color: #111823; border: 1px solid #1d2938; border-radius: 14px; }
            QFrame#pill { background-color: #0d1420; border: 1px solid #1e2a3a; border-radius: 12px; }
            QLabel#bigValue { font-size: 64px; font-weight: 800; color: #5eead4; }
            QLabel#unitLabel { font-size: 20px; font-weight: 600; color: #8fa3ba; padding-bottom: 12px; }
            QLabel#kvKey { color: #7b8da5; font-size: 12px; }
            QLabel#kvVal { color: #e6edf6; font-size: 13px; font-weight: 600; }
            QLabel#statLabel { color: #7b8da5; font-size: 12px; }
            QComboBox { background: #0f1622; border: 1px solid #243449; border-radius: 8px;
                        padding: 6px 10px; color: #dbe6f3; min-width: 110px; }
            QComboBox::drop-down { border: none; }
            QComboBox QAbstractItemView { background: #0f1622; color: #dbe6f3;
                                          selection-background-color: #14b8a6; }
            QPushButton { background: #182334; border: 1px solid #243449; border-radius: 8px;
                          padding: 7px 14px; color: #dbe6f3; }
            QPushButton:hover { background: #1f2d42; }
            QPushButton:disabled { color: #5a6b80; }
            QPushButton#primary { background: #14b8a6; border: none; color: #05201c; font-weight: 700; }
            QPushButton#primary:hover { background: #2dd4bf; }
            QPushButton#primary:disabled { background: #1f3b39; color: #597a76; }
            QPlainTextEdit { background: #0d1420; border: 1px solid #1d2938; border-radius: 10px;
                             color: #9fb2c8; font-family: "JetBrains Mono", "DejaVu Sans Mono", monospace;
                             font-size: 11px; }
            """
        )

    def _make_card(self, title):
        card = QFrame()
        card.setObjectName("card")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(16, 12, 16, 14)
        lay.setSpacing(8)
        if title:
            lbl = QLabel(title)
            lbl.setObjectName("cardTitle")
            lay.addWidget(lbl)
        return card, lay

    def _kv(self, grid, row, key, value="—"):
        k = QLabel(key)
        k.setObjectName("kvKey")
        v = QLabel(value)
        v.setObjectName("kvVal")
        v.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        grid.addWidget(k, row, 0)
        grid.addWidget(v, row, 1)
        return v

    def _edit_label(self, text):
        lbl = QLabel(text)
        lbl.setObjectName("kvKey")
        return lbl

    def _legend(self, color, text):
        row = QHBoxLayout()
        row.setSpacing(5)
        dot = QLabel("■")
        dot.setStyleSheet(f"color: {color}; font-size: 11px;")
        lbl = QLabel(text)
        lbl.setStyleSheet("color: #7b8da5; font-size: 11px;")
        row.addWidget(dot)
        row.addWidget(lbl)
        wrap = QWidget()
        wrap.setLayout(row)
        return wrap

    def _refresh_ports(self):
        current = self.port_combo.currentText()
        self.port_combo.clear()
        self.port_combo.addItems(list_ports())
        idx = self.port_combo.findText(current)
        if idx >= 0:
            self.port_combo.setCurrentIndex(idx)

    def _append_log(self, text):
        line = f"[{time.strftime('%H:%M:%S')}] {text}"
        self.log_view.appendPlainText(line)
        if self.smoke:
            print(line, flush=True)

    def _set_status(self, connected, text):
        if connected:
            self.status_dot.setStyleSheet("color: #34d399; font-size: 15px;")
            self.status_label.setStyleSheet("color: #6ee7b7;")
        else:
            self.status_dot.setStyleSheet("color: #64748b; font-size: 15px;")
            self.status_label.setStyleSheet("color: #94a3b8;")
        self.status_label.setText(text)

    def _toggle_connection(self):
        if self.worker is not None:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.port_combo.currentText().strip()
        if not port:
            return
        self.worker = SerialWorker(port)
        self.worker.distanceSample.connect(self._on_distance)
        self.worker.reportFrame.connect(self._on_report_frame)
        self.worker.reportModeChanged.connect(self._on_report_mode_changed)
        self.worker.log.connect(self._append_log)
        self.worker.connectionChanged.connect(self._on_connection_changed)
        self.worker.deviceInfo.connect(self._on_device_info)
        self.worker.paramsUpdated.connect(self._on_params)
        self.analytics.reset()
        self.energy_chart.clear()
        self.analytics_panel.set_state(self.analytics.state, [])
        self.connect_btn.setEnabled(False)
        self.connect_btn.setText("连接中…")
        self.worker.start()

    def _disconnect(self):
        worker = self.worker
        self.worker = None
        if worker is not None:
            worker.stop()
            worker.wait(1500)
        self.connect_btn.setEnabled(True)
        self.connect_btn.setText("连接")
        self.port_combo.setEnabled(True)
        self.query_btn.setEnabled(False)
        self.mode_btn.setEnabled(False)
        self.mode_btn.setChecked(False)
        self.apply_btn.setEnabled(False)
        self.save_btn.setEnabled(False)
        self._set_status(False, "未连接")

    def _on_connection_changed(self, ok, msg):
        if ok:
            self.connect_btn.setEnabled(True)
            self.connect_btn.setText("断开")
            self.port_combo.setEnabled(False)
            self.query_btn.setEnabled(True)
            self.mode_btn.setEnabled(True)
            self.apply_btn.setEnabled(True)
            self.save_btn.setEnabled(True)
            self._set_status(True, "已连接")
            self._append_log(msg)
            QTimer.singleShot(900, self._request_params)
        else:
            self._append_log(msg)
            self._set_status(False, "未连接")
            if self.worker is not None:
                self.worker.wait(500)
                self.worker = None
            self.connect_btn.setEnabled(True)
            self.connect_btn.setText("连接")
            self.port_combo.setEnabled(True)
            self.query_btn.setEnabled(False)
            self.mode_btn.setEnabled(False)
            self.apply_btn.setEnabled(False)
            self.save_btn.setEnabled(False)

    def _request_params(self):
        if self.worker is not None:
            self.worker.request("query")
            self._append_log("读取雷达参数…")

    def _toggle_report_mode(self, checked):
        if self.worker is None:
            return
        self.worker.request("report_on" if checked else "report_off")
        self._append_log("切换到上报模式…" if checked else "切换到运行模式…")

    def _on_report_mode_changed(self, on):
        self.mode_btn.setChecked(on)
        if not on:
            self.energy_chart.clear()

    def _on_report_frame(self, frame):
        self.energy_chart.set_data(frame["energies"], frame["dist"])
        self._ingest_sample(time.time(), frame["dist"])

    def _apply_params(self, save):
        if self.worker is None:
            return
        values = {}
        try:
            if self.edit_min.text().strip():
                values[0x0000] = max(0, min(105, int(self.edit_min.text())))
            if self.edit_max.text().strip():
                values[0x0001] = max(0, min(105, int(self.edit_max.text())))
            if self.edit_delay.text().strip():
                values[0x0004] = max(0, min(65535, int(self.edit_delay.text())))
        except ValueError:
            self._append_log("参数必须是整数")
            return
        if not values:
            self._append_log("没有填写要修改的参数")
            return
        self.worker.request(("write", values, save))
        self._append_log("写入参数: " + ", ".join(f"{k:#06x}={v}" for k, v in values.items())
                         + ("（并保存）" if save else ""))
        QTimer.singleShot(1600, self._request_params)

    def _on_distance(self, t, cm):
        self._ingest_sample(t, cm)

    def _ingest_sample(self, t, cm):
        self.big_value.setText(f"{cm / 100.0:.2f}")
        self.dist_cm_label.setText(f"{cm} cm")
        self.chart.add_sample(t, cm)
        for ev in self.analytics.feed(t, cm):
            self._append_log(f"[场景] {ev.text}")
        self.analytics_panel.set_state(self.analytics.state, list(self.analytics.events))
        self._recent.append((t, cm))
        cutoff = t - 60.0
        while self._recent and self._recent[0][0] < cutoff:
            self._recent.popleft()
        self._rate_times.append(t)
        if cm > 0:
            self.presence_dot.setStyleSheet("color: #34d399;")
            self.presence_label.setText("检测到目标")
            self.presence_label.setStyleSheet("color: #6ee7b7;")
        else:
            self.presence_dot.setStyleSheet("color: #64748b;")
            self.presence_label.setText("无人")
            self.presence_label.setStyleSheet("color: #94a3b8;")
        vals = [v for _, v in self._recent]
        if vals:
            self.stats_label.setText(
                f"最小 {min(vals) / 100:.2f} m · 最大 {max(vals) / 100:.2f} m · "
                f"平均 {sum(vals) / len(vals) / 100:.2f} m · 最近 60 s {len(vals)} 个点"
            )

    def _update_rate(self):
        if self.worker is None:
            return
        now = time.time()
        while self._rate_times and self._rate_times[0] < now - 3.0:
            self._rate_times.popleft()
        rate = len(self._rate_times) / 3.0
        self.lbl_rate.setText(f"{rate:.1f} 次/秒")

    def _on_device_info(self, info):
        self.lbl_version.setText(str(info.get("version", "—")))
        proto = info.get("protocol")
        self.lbl_proto.setText(f"0x{proto:04X}" if proto is not None else "—")
        buf = info.get("buffer")
        self.lbl_buffer.setText(f"{buf} 字节" if buf is not None else "—")
        self._append_log(f"设备信息: 固件 {info.get('version')}, 协议 0x{proto:04X}, 缓冲 {buf}")

    def _on_params(self, params):
        def get(pid, default=0):
            return params.get(pid, default)

        self._last_params = params
        min_gate = get(0x0000)
        max_gate = get(0x0001)
        delay = get(0x0004)
        interference = get(0x0005)
        self.lbl_min_gate.setText(f"{min_gate}  ({min_gate * 0.1:.1f} m)")
        self.lbl_max_gate.setText(f"{max_gate}  ({max_gate * 0.1:.1f} m)")
        self.lbl_delay.setText(f"{delay} s")
        if not self.edit_min.text().strip():
            self.edit_min.setPlaceholderText(str(min_gate))
        if not self.edit_max.text().strip():
            self.edit_max.setPlaceholderText(str(max_gate))
        if not self.edit_delay.text().strip():
            self.edit_delay.setPlaceholderText(str(delay))
        inter_map = {0: "未检测", 1: "无干扰", 2: "有干扰"}
        self.lbl_interference.setText(inter_map.get(interference, str(interference)))
        auto = params.get("auto_progress")
        self.lbl_auto.setText(f"{auto} %" if auto is not None else "—")
        if max_gate:
            self.chart.set_max_distance(max_gate * 10)
            self.analytics.zone_hi_cm = max_gate * 10
        motion = [get(0x0010 + i) for i in range(16)]
        micro = [get(0x0030 + i) for i in range(16)]
        self.bars.set_data(motion, micro)
        self._append_log(
            f"参数: 距离门 {min_gate}–{max_gate} ({min_gate * 0.1:.1f}–{max_gate * 0.1:.1f} m), "
            f"消失延迟 {delay}s, 电源干扰 {inter_map.get(interference, interference)}, "
            f"自动门限 {auto}%"
        )

    def closeEvent(self, event):
        self._rate_timer.stop()
        self.chart.stop()
        if self.worker is not None:
            self.worker.stop()
            self.worker.wait(4000)
            self.worker = None
        super().closeEvent(event)


def main():
    port = None
    argv = sys.argv[1:]
    if "--port" in argv:
        idx = argv.index("--port")
        if idx + 1 < len(argv):
            port = argv[idx + 1]
    smoke = "--smoke" in argv

    app = QApplication(sys.argv)
    window = MainWindow(initial_port=port, smoke=smoke)
    window.show()
    if smoke:
        QTimer.singleShot(200, window._connect)
        QTimer.singleShot(7000, window.close)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
