"""ARES 관제 UI 화면 (PyQt5 위젯, 어두운 관제실 테마).

ROS 에 직접 의존하지 않는다. MainWindow 는 backend 객체(rescue_ui 의
RescueUiNode)에서 최신 데이터를 읽어 10 Hz 로 화면을 갱신한다.

backend 가 제공해야 하는 것
  robots            {1: RobotData, 2: RobotData}
  map_msg, map_seq  최신 OccupancyGrid (와 수신 횟수)
  victim_positions, victims_seq
  mission_state     str 또는 None
  odom_timeout      float [s]
  pop_events()      [(시각 문자열, 내용), ...]
  now_text()        현재 시각 문자열
  request(kind)     'start' / 'stop' 서비스 호출
  poll()            서비스 응답 시간 초과 검사
"""

import html
import math
import time

from PyQt5.QtCore import QPointF, QRectF, QSize, Qt, pyqtSignal
from PyQt5.QtGui import (
    QColor, QFont, QImage, QPainter, QPainterPath, QPalette, QPen, QPolygonF,
    qRgb,
)
from PyQt5.QtWidgets import (
    QAbstractItemView, QApplication, QFrame, QGridLayout, QHBoxLayout,
    QHeaderView, QLabel, QMainWindow, QPlainTextEdit, QPushButton, QScrollArea,
    QSizePolicy, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout,
    QWidget,
)

from ares_ui import mission_states as ms
from ares_ui.map_geometry import (
    DEFAULT_GEOMETRY, MapGeometry, occupancy_to_gray8, UNKNOWN_GRAY,
    yaw_from_quaternion,
)
from ares_ui.ui_model import VictimTracker

# ---------------------------------------------------------------------------
# 테마
# ---------------------------------------------------------------------------
BG = '#0b1016'
PANEL = '#121a23'
PANEL_2 = '#18222d'
BORDER = '#223142'
TEXT = '#e6edf3'
MUTED = '#8b9bb0'
DIM = '#526175'
ACCENT = '#38bdf8'
OK = '#3ddc97'
WARN = '#ffb020'
ERR = '#ff5c6c'

MAP_FREE = QColor('#1a2531')
MAP_WALL = QColor('#d8e4f0')
MAP_UNKNOWN = QColor('#0f151c')

ROBOT_IDS = (1, 2)
ROBOT_COLORS = {1: QColor('#3b9eff'), 2: QColor('#ff9f43')}
ROBOT_NAMES = {1: '1호기', 2: '2호기'}
ROBOT_ROLES = {1: '정찰', 2: '지원'}
VICTIM_COLOR = QColor('#ff4d5e')
OFFLINE_COLOR = QColor('#5b6b80')

STATE_COLORS = {
    ms.IDLE: MUTED,
    ms.DONE: OK,
    ms.ERROR: ERR,
    ms.VICTIM_FOUND: ERR,
    ms.DELIVERING: WARN,
    ms.DISPATCH_R2: '#ff9f43',
}
DEFAULT_STATE_COLOR = ACCENT

FONT_UI = ("'Pretendard', 'Noto Sans CJK KR', 'Noto Sans KR', 'NanumGothic', "
           "'Apple SD Gothic Neo', 'Malgun Gothic', sans-serif")
FONT_MONO = ("'JetBrains Mono', 'D2Coding', 'DejaVu Sans Mono', 'Menlo', "
             "'Consolas', monospace")

STYLE = f"""
QMainWindow, QWidget#root {{ background: {BG}; }}
QWidget {{ color: {TEXT}; font-family: {FONT_UI}; font-size: 13px; }}
QLabel {{ background: transparent; }}
QFrame#card {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 10px; }}
QFrame#header {{ background: {PANEL}; border-bottom: 1px solid {BORDER}; }}
QLabel#cardTitle {{ color: {MUTED}; font-size: 11px; font-weight: 700;
                    letter-spacing: 1px; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#dim {{ color: {DIM}; font-size: 11px; }}
QLabel#metricCap {{ color: {DIM}; font-size: 10px; font-weight: 700; letter-spacing: 1px; }}
QLabel#metric {{ font-family: {FONT_MONO}; font-size: 15px; font-weight: 600; }}
QLabel#clock {{ font-family: {FONT_MONO}; font-size: 15px; color: {TEXT}; }}
QPushButton {{ background: {PANEL_2}; border: 1px solid {BORDER}; border-radius: 6px;
               padding: 5px 12px; color: {TEXT}; }}
QPushButton:hover {{ border-color: {ACCENT}; }}
QPushButton:pressed {{ background: #0f1720; }}
QPushButton#startBtn {{ background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                         stop:0 #23c768, stop:1 #138a45);
                        border: 1px solid #2fe07b; border-radius: 8px;
                        font-size: 17px; font-weight: 800; color: white; }}
QPushButton#startBtn:hover {{ background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                               stop:0 #34d97a, stop:1 #1a9c52); }}
QPushButton#startBtn:pressed {{ background: #117a3d; }}
QPushButton#stopBtn {{ background: rgba(255, 77, 94, 0.08); border: 2px solid {ERR};
                       border-radius: 8px; font-size: 17px; font-weight: 800;
                       color: {ERR}; }}
QPushButton#stopBtn:hover {{ background: rgba(255, 77, 94, 0.2); }}
QPushButton#stopBtn:pressed {{ background: rgba(255, 77, 94, 0.35); }}
QPushButton#tool {{ padding: 3px 10px; font-size: 12px; }}
QTableWidget {{ background: {PANEL}; border: none; gridline-color: {BORDER};
                selection-background-color: #1d3a55; alternate-background-color: #141e28; }}
QTableWidget::item {{ padding: 4px; border: none; }}
QHeaderView::section {{ background: {PANEL_2}; color: {MUTED}; border: none;
                        border-bottom: 1px solid {BORDER}; padding: 6px;
                        font-size: 11px; font-weight: 700; }}
QPlainTextEdit#log {{ background: #080c11; border: 1px solid {BORDER}; border-radius: 6px;
                      font-family: {FONT_MONO}; font-size: 12px; padding: 4px; }}
QScrollArea {{ background: transparent; border: none; }}
QWidget#rightPanel {{ background: transparent; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 2px; }}
QScrollBar::handle:vertical {{ background: #2a3a4d; border-radius: 4px; min-height: 24px; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px; }}
QScrollBar::handle:horizontal {{ background: #2a3a4d; border-radius: 4px; min-width: 24px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: transparent; }}
QSplitter::handle {{ background: {BG}; }}
QToolTip {{ background: {PANEL_2}; color: {TEXT}; border: 1px solid {BORDER}; }}
"""


def apply_theme(app):
    """Fusion 스타일 + 어두운 팔레트 (기본 위젯 배경이 하얗게 튀지 않도록)."""
    app.setStyle('Fusion')
    pal = QPalette()
    for role, color in (
        (QPalette.Window, BG), (QPalette.WindowText, TEXT), (QPalette.Base, PANEL),
        (QPalette.AlternateBase, PANEL_2), (QPalette.Text, TEXT),
        (QPalette.Button, PANEL_2), (QPalette.ButtonText, TEXT),
        (QPalette.Highlight, '#1d3a55'), (QPalette.HighlightedText, TEXT),
        (QPalette.ToolTipBase, PANEL_2), (QPalette.ToolTipText, TEXT),
    ):
        pal.setColor(role, QColor(color))
    app.setPalette(pal)


def _num(value):
    """표시 반올림 후 -0.00 이 되지 않도록."""
    return 0.0 if abs(value) < 0.005 else value


def _font(size, weight=QFont.Normal):
    f = QFont()
    f.setPointSizeF(size)
    f.setWeight(weight)
    return f


def _card(title=None):
    """둥근 패널 + (선택) 작은 제목. (frame, layout) 을 돌려준다."""
    frame = QFrame()
    frame.setObjectName('card')
    lay = QVBoxLayout(frame)
    lay.setContentsMargins(14, 12, 14, 12)
    lay.setSpacing(8)
    if title:
        t = QLabel(title)
        t.setObjectName('cardTitle')
        lay.addWidget(t)
    return frame, lay


def _map_color_table():
    """occupancy_to_gray8 의 회색값 → 테마 색 (Indexed8 팔레트)."""
    table = []
    for g in range(256):
        if g == UNKNOWN_GRAY:
            c = MAP_UNKNOWN
        else:
            k = g / 255.0  # 0 = 장애물, 1 = 빈 곳
            c = QColor(
                round(MAP_WALL.red() + (MAP_FREE.red() - MAP_WALL.red()) * k),
                round(MAP_WALL.green() + (MAP_FREE.green() - MAP_WALL.green()) * k),
                round(MAP_WALL.blue() + (MAP_FREE.blue() - MAP_WALL.blue()) * k))
        table.append(qRgb(c.red(), c.green(), c.blue()))
    return table


_MAP_COLOR_TABLE = _map_color_table()


def _pill(p, rect, fill, border=None, radius=None):
    p.setPen(QPen(border, 1) if border is not None else Qt.NoPen)
    p.setBrush(fill)
    r = rect.height() / 2 if radius is None else radius
    p.drawRoundedRect(rect, r, r)


# ---------------------------------------------------------------------------
# 지도 뷰
# ---------------------------------------------------------------------------
class MapView(QWidget):
    """OccupancyGrid 와 로봇/경로/요구조자를 그리는 확대·이동 가능한 뷰."""

    cursor_world_changed = pyqtSignal(object)   # (x, y) 또는 None

    MIN_SCALE = 0.02
    MAX_SCALE = 200.0
    ARROW_SIZE = 24.0

    def __init__(self, parent=None):
        super().__init__(parent)
        self.map_geom = DEFAULT_GEOMETRY
        self.image = None
        self.scale = 1.0
        self.offset = QPointF(0.0, 0.0)
        self.auto_fit = True
        self._drag_last = None
        self._cursor = None
        self.robots = {}
        self.connected = {}
        self.victims = []
        self.setMouseTracking(True)
        self.setMinimumSize(320, 240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    # ----- 데이터 ---------------------------------------------------------
    def set_map(self, geom, image):
        self.map_geom = geom
        self.image = image
        if self.auto_fit:
            self.fit_view()
        self.update()

    def set_overlays(self, robots, connected, victims):
        self.robots = robots
        self.connected = connected
        self.victims = victims
        self.update()

    # ----- 좌표 -----------------------------------------------------------
    def world_to_screen(self, x, y):
        u, v = self.map_geom.world_to_pixel(x, y)
        return QPointF(self.offset.x() + u * self.scale,
                       self.offset.y() + v * self.scale)

    def screen_to_world(self, pos):
        u = (pos.x() - self.offset.x()) / self.scale
        v = (pos.y() - self.offset.y()) / self.scale
        return self.map_geom.pixel_to_world(u, v)

    def fit_view(self):
        """지도 전체가 보이도록 맞춘다."""
        self.auto_fit = True
        margin = 16
        g = self.map_geom
        avail_w = max(self.width() - 2 * margin, 10)
        avail_h = max(self.height() - 2 * margin, 10)
        self.scale = min(avail_w / g.width, avail_h / g.height)
        self.offset = QPointF((self.width() - g.width * self.scale) / 2.0,
                              (self.height() - g.height * self.scale) / 2.0)
        self.update()

    def zoom(self, factor, center=None):
        if center is None:
            center = QPointF(self.width() / 2.0, self.height() / 2.0)
        new_scale = min(max(self.scale * factor, self.MIN_SCALE), self.MAX_SCALE)
        f = new_scale / self.scale
        self.offset = QPointF(center.x() - (center.x() - self.offset.x()) * f,
                              center.y() - (center.y() - self.offset.y()) * f)
        self.scale = new_scale
        self.auto_fit = False
        self.update()

    # ----- 입력 -----------------------------------------------------------
    def resizeEvent(self, event):
        if self.auto_fit:
            self.fit_view()
        super().resizeEvent(event)

    def wheelEvent(self, event):
        dy = event.angleDelta().y()
        if dy:
            self.zoom(1.0015 ** dy, QPointF(event.pos()))   # 휠 한 칸 ≈ 1.2배
        event.accept()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._drag_last = event.pos()
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        if self._drag_last is not None:
            d = event.pos() - self._drag_last
            self._drag_last = event.pos()
            self.offset += QPointF(d)
            self.auto_fit = False
        self._cursor = self.screen_to_world(event.pos())
        self.cursor_world_changed.emit(self._cursor)
        self.update()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._drag_last = None
            self.unsetCursor()

    def mouseDoubleClickEvent(self, event):
        self.fit_view()

    def leaveEvent(self, event):
        self._cursor = None
        self.cursor_world_changed.emit(None)
        self.update()
        super().leaveEvent(event)

    # ----- 그리기 ---------------------------------------------------------
    def paintEvent(self, event):
        p = QPainter(self)
        clip = QPainterPath()
        clip.addRoundedRect(QRectF(self.rect()), 8, 8)
        p.setClipPath(clip)
        p.fillRect(self.rect(), QColor(BG))
        g = self.map_geom
        img_rect = QRectF(self.offset.x(), self.offset.y(),
                          g.width * self.scale, g.height * self.scale)
        if self.image is not None:
            p.setRenderHint(QPainter.SmoothPixmapTransform, self.scale < 1.0)
            p.drawImage(img_rect, self.image)
        else:
            p.fillRect(img_rect, QColor(PANEL))
            self._draw_grid(p)

        p.setRenderHint(QPainter.Antialiasing, True)
        r1 = self.robots.get(1)
        if r1 is not None and len(r1.trail) >= 2:
            self._draw_trail(p, r1.trail, ROBOT_COLORS[1])
        for rid in ROBOT_IDS:
            r = self.robots.get(rid)
            if r is not None and len(r.plan) >= 2:
                self._draw_plan(p, r.plan, ROBOT_COLORS[rid])
        pulse = (time.monotonic() % 1.6) / 1.6
        for v in self.victims:
            self._draw_victim(p, v, pulse)
        for rid in ROBOT_IDS:
            r = self.robots.get(rid)
            if r is not None and r.has_pose:
                self._draw_robot(p, rid, r, self.connected.get(rid, False))

        self._draw_scale_bar(p)
        self._draw_north(p)
        self._draw_cursor_hud(p)
        if self.image is None:
            self._draw_banner(p, '지도(/map) 수신 대기 중 · 1 m 격자')
        p.end()

    def _draw_grid(self, p):
        xmin, ymin, xmax, ymax = self.map_geom.world_bounds()
        px_per_m = self.scale / self.map_geom.resolution
        step = 1 if px_per_m >= 6 else 5
        minor = QPen(QColor('#1b2733'), 1)
        major = QPen(QColor('#263646'), 1)
        axis = QPen(QColor('#35506b'), 1.5)
        for i in range(math.ceil(xmin), math.floor(xmax) + 1):
            if i % step:
                continue
            p.setPen(axis if i == 0 else major if i % 5 == 0 else minor)
            p.drawLine(self.world_to_screen(i, ymin), self.world_to_screen(i, ymax))
        for j in range(math.ceil(ymin), math.floor(ymax) + 1):
            if j % step:
                continue
            p.setPen(axis if j == 0 else major if j % 5 == 0 else minor)
            p.drawLine(self.world_to_screen(xmin, j), self.world_to_screen(xmax, j))

    def _poly(self, points):
        return QPolygonF([self.world_to_screen(x, y) for x, y in points])

    def _draw_trail(self, p, points, color):
        poly = self._poly(points)
        glow = QColor(color)
        glow.setAlpha(45)
        for width, c in ((9.0, glow), (2.6, QColor(color))):
            pen = QPen(c, width)
            pen.setCapStyle(Qt.RoundCap)
            pen.setJoinStyle(Qt.RoundJoin)
            p.setPen(pen)
            p.setBrush(Qt.NoBrush)
            p.drawPolyline(poly)

    def _draw_plan(self, p, points, color):
        c = QColor(color)
        c.setAlpha(230)
        pen = QPen(c, 2.0, Qt.CustomDashLine)
        pen.setDashPattern([4, 3])
        pen.setCapStyle(Qt.RoundCap)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        p.drawPolyline(self._poly(points))
        # 목표점 표시
        goal = self.world_to_screen(*points[-1])
        p.setPen(QPen(c, 2))
        p.drawEllipse(goal, 6, 6)
        p.setBrush(c)
        p.setPen(Qt.NoPen)
        p.drawEllipse(goal, 2.2, 2.2)

    def _draw_robot(self, p, rid, r, connected):
        c = self.world_to_screen(r.x, r.y)
        # 방향은 map 좌표에서 1 m 앞 점을 변환해서 구한다 (y 반전·origin yaw 자동 반영)
        tip = self.world_to_screen(r.x + math.cos(r.yaw), r.y + math.sin(r.yaw))
        dx, dy = tip.x() - c.x(), tip.y() - c.y()
        n = math.hypot(dx, dy)
        dx, dy = (dx / n, dy / n) if n > 1e-9 else (1.0, 0.0)
        d = QPointF(dx, dy)
        perp = QPointF(-dy, dx)
        L = self.ARROW_SIZE
        color = QColor(ROBOT_COLORS[rid] if connected else OFFLINE_COLOR)

        halo = QColor(color)
        halo.setAlpha(50)
        p.setPen(Qt.NoPen)
        p.setBrush(halo)
        p.drawEllipse(c, L * 0.85, L * 0.85)
        halo.setAlpha(90)
        p.setPen(QPen(halo, 1.2))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(c, L * 0.85, L * 0.85)

        poly = QPolygonF([
            c + d * (0.62 * L),
            c - d * (0.4 * L) + perp * (0.4 * L),
            c - d * (0.12 * L),
            c - d * (0.4 * L) - perp * (0.4 * L),
        ])
        p.setPen(QPen(QColor('#0b1016'), 1.6))
        p.setBrush(color)
        p.drawPolygon(poly)

        text = ROBOT_NAMES[rid] if connected else f'{ROBOT_NAMES[rid]} · 끊김'
        p.setFont(_font(8.5, QFont.Bold))
        fm = p.fontMetrics()
        w = fm.horizontalAdvance(text) + 14
        h = fm.height() + 4
        # 두 로봇이 붙어 있어도 겹치지 않게 1호기는 위, 2호기는 아래에 이름을 단다
        y = c.y() - L - h + 2 if rid == 1 else c.y() + L - 2
        rect = QRectF(c.x() - w / 2, y, w, h)
        _pill(p, rect, QColor(11, 16, 22, 220), color)
        p.setPen(color.lighter(120))
        p.drawText(rect, Qt.AlignCenter, text)

    def _draw_victim(self, p, v, pulse):
        c = self.world_to_screen(v.x, v.y)
        ring = QColor(VICTIM_COLOR)
        ring.setAlpha(int(200 * (1.0 - pulse)))
        p.setPen(QPen(ring, 2))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(c, 10 + 18 * pulse, 10 + 18 * pulse)
        glow = QColor(VICTIM_COLOR)
        glow.setAlpha(60)
        p.setPen(Qt.NoPen)
        p.setBrush(glow)
        p.drawEllipse(c, 15, 15)
        p.setPen(QPen(QColor('#ffffff'), 2))
        p.setBrush(VICTIM_COLOR)
        p.drawEllipse(c, 10, 10)
        p.setPen(Qt.white)
        p.setFont(_font(8.5, QFont.Black))
        p.drawText(QRectF(c.x() - 10, c.y() - 10, 20, 20), Qt.AlignCenter, str(v.vid))

    def _draw_scale_bar(self, p):
        px_per_m = self.scale / self.map_geom.resolution
        if px_per_m <= 0:
            return
        length_m = 1.0
        for cand in (0.5, 1, 2, 5, 10, 20, 50, 100):
            length_m = cand
            if cand * px_per_m >= 70:
                break
        length_px = length_m * px_per_m
        x0, y0 = 18, self.height() - 18
        _pill(p, QRectF(x0 - 8, y0 - 24, length_px + 16, 32),
              QColor(11, 16, 22, 200), QColor(BORDER), 6)
        p.setPen(QPen(QColor(TEXT), 2))
        p.drawLine(QPointF(x0, y0), QPointF(x0 + length_px, y0))
        p.drawLine(QPointF(x0, y0 - 5), QPointF(x0, y0))
        p.drawLine(QPointF(x0 + length_px, y0 - 5), QPointF(x0 + length_px, y0))
        p.setFont(_font(8.5, QFont.Bold))
        p.drawText(QRectF(x0, y0 - 22, length_px, 14), Qt.AlignCenter, f'{length_m:g} m')

    def _draw_north(self, p):
        """map +y(북) 방향 표시. origin yaw 가 있으면 함께 돈다."""
        c = QPointF(self.width() - 30, 32)
        a = self.world_to_screen(0.0, 0.0)
        b = self.world_to_screen(0.0, 1.0)
        dx, dy = b.x() - a.x(), b.y() - a.y()
        n = math.hypot(dx, dy) or 1.0
        d = QPointF(dx / n, dy / n)
        perp = QPointF(-d.y(), d.x())
        _pill(p, QRectF(c.x() - 18, c.y() - 18, 36, 36), QColor(11, 16, 22, 200),
              QColor(BORDER))
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(ERR))
        p.drawPolygon(QPolygonF([c + d * 11, c + perp * 5, c - perp * 5]))
        p.setBrush(QColor(MUTED))
        p.drawPolygon(QPolygonF([c - d * 11, c + perp * 5, c - perp * 5]))
        p.setPen(QColor(TEXT))
        p.setFont(_font(7.5, QFont.Bold))
        p.drawText(QRectF(c.x() - 18, c.y() + 18, 36, 14), Qt.AlignCenter, 'N (+y)')

    def _draw_cursor_hud(self, p):
        if self._cursor is None:
            return
        text = f'x {self._cursor[0]:7.2f}   y {self._cursor[1]:7.2f}  m'
        f = QFont('monospace')
        f.setStyleHint(QFont.Monospace)
        f.setPointSizeF(9)
        p.setFont(f)
        w = p.fontMetrics().horizontalAdvance(text) + 18
        rect = QRectF(12, 12, w, 24)
        _pill(p, rect, QColor(11, 16, 22, 210), QColor(BORDER), 6)
        p.setPen(QColor(TEXT))
        p.drawText(rect, Qt.AlignCenter, text)

    def _draw_banner(self, p, text):
        p.setFont(_font(10.5, QFont.Bold))
        w = p.fontMetrics().horizontalAdvance(text) + 32
        rect = QRectF((self.width() - w) / 2, 18, w, 30)
        _pill(p, rect, QColor(11, 16, 22, 220), QColor(ACCENT))
        p.setPen(QColor(ACCENT))
        p.drawText(rect, Qt.AlignCenter, text)


# ---------------------------------------------------------------------------
# 오른쪽 패널 위젯
# ---------------------------------------------------------------------------
class StepBar(QWidget):
    """1~4 단계 진행 표시 (원 + 연결선 스텝퍼)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.state = None
        self.setMinimumHeight(66)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def sizeHint(self):
        return QSize(360, 66)

    def set_state(self, state):
        self.state = state
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        phases = list(ms.PHASE_LABELS.items())
        n = len(phases)
        current = ms.phase_of(self.state)
        done_all = self.state == ms.DONE
        w = self.width()
        r = 13
        cy = 18
        xs = [w * (i + 0.5) / n for i in range(n)]

        def status(phase):
            if done_all or (current is not None and phase < current):
                return 'done'
            return 'current' if phase == current else 'todo'

        for i in range(n - 1):
            done = status(phases[i + 1][0]) in ('done', 'current')
            p.setPen(QPen(QColor(OK if done else BORDER), 3))
            p.drawLine(QPointF(xs[i] + r + 3, cy), QPointF(xs[i + 1] - r - 3, cy))

        for x, (phase, name) in zip(xs, phases):
            s = status(phase)
            c = QPointF(x, cy)
            if s == 'current':
                glow = QColor(WARN)
                glow.setAlpha(60)
                p.setPen(Qt.NoPen)
                p.setBrush(glow)
                p.drawEllipse(c, r + 6, r + 6)
                p.setBrush(QColor(WARN))
                p.setPen(QPen(QColor('#ffd27a'), 1.5))
            elif s == 'done':
                p.setBrush(QColor(OK))
                p.setPen(Qt.NoPen)
            else:
                p.setBrush(QColor(PANEL_2))
                p.setPen(QPen(QColor(BORDER), 2))
            p.drawEllipse(c, r, r)
            p.setFont(_font(9.5, QFont.Black))
            if s == 'done':
                p.setPen(QPen(QColor('#0b1016'), 2.4, Qt.SolidLine, Qt.RoundCap,
                              Qt.RoundJoin))
                p.drawPolyline(QPolygonF([QPointF(x - 5, cy), QPointF(x - 1.5, cy + 4),
                                          QPointF(x + 5.5, cy - 4)]))
            else:
                p.setPen(QColor('#0b1016') if s == 'current' else QColor(DIM))
                p.drawText(QRectF(x - r, cy - r, 2 * r, 2 * r), Qt.AlignCenter, str(phase))
            p.setFont(_font(9, QFont.Bold if s == 'current' else QFont.Normal))
            p.setPen(QColor({'done': OK, 'current': WARN, 'todo': DIM}[s]))
            p.drawText(QRectF(x - w / n / 2, cy + r + 6, w / n, 18), Qt.AlignCenter, name)
        p.end()


class HeadingDial(QWidget):
    """로봇 방향 다이얼 (map 기준, 위쪽 = +y)."""

    def __init__(self, color, parent=None):
        super().__init__(parent)
        self.color = QColor(color)
        self.yaw = None
        self.active = False
        self.setFixedSize(50, 50)

    def set_heading(self, yaw, active):
        self.yaw = yaw
        self.active = active
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        c = QPointF(self.width() / 2, self.height() / 2)
        r = min(self.width(), self.height()) / 2 - 3
        p.setPen(QPen(QColor(BORDER), 2))
        p.setBrush(QColor('#0d141c'))
        p.drawEllipse(c, r, r)
        p.setPen(QPen(QColor(DIM), 1.5))
        for k in range(8):
            a = k * math.pi / 4
            inner = r - (6 if k % 2 == 0 else 3)
            p.drawLine(c + QPointF(math.cos(a) * inner, math.sin(a) * inner),
                       c + QPointF(math.cos(a) * (r - 1), math.sin(a) * (r - 1)))
        if self.yaw is not None:
            color = self.color if self.active else OFFLINE_COLOR
            d = QPointF(math.cos(self.yaw), -math.sin(self.yaw))   # 화면 y 반전
            perp = QPointF(-d.y(), d.x())
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(color))
            p.drawPolygon(QPolygonF([c + d * (r - 7), c + perp * 5 - d * 6,
                                     c - perp * 5 - d * 6]))
        p.setBrush(QColor(TEXT))
        p.drawEllipse(c, 2.5, 2.5)
        p.end()


class RobotCard(QFrame):
    """로봇 한 대의 연결 상태와 자세."""

    def __init__(self, rid, parent=None):
        super().__init__(parent)
        self.setObjectName('card')
        color = ROBOT_COLORS[rid].name()
        self.setStyleSheet(
            f'QFrame#card {{ border-top: 3px solid {color}; }}')
        lay = QVBoxLayout(self)
        lay.setContentsMargins(12, 10, 12, 12)
        lay.setSpacing(8)

        head = QHBoxLayout()
        name = QLabel(f'<span style="color:{color}; font-size:15px; font-weight:800">'
                      f'{ROBOT_NAMES[rid]}</span>'
                      f'<span style="color:{MUTED}; font-size:12px">&nbsp; '
                      f'{ROBOT_ROLES[rid]}</span>')
        name.setTextFormat(Qt.RichText)
        head.addWidget(name)
        head.addStretch(1)
        self.status = QLabel()
        self.status.setAlignment(Qt.AlignCenter)
        head.addWidget(self.status)
        lay.addLayout(head)

        body = QHBoxLayout()
        body.setSpacing(14)
        self.dial = HeadingDial(color)
        body.addWidget(self.dial, 0, Qt.AlignVCenter)
        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(2)
        self.values = {}
        metrics = (('x', 'X'), ('y', 'Y'), ('heading', '방향'), ('speed', '속도'))
        for i, (key, cap) in enumerate(metrics):
            c = QLabel(cap)
            c.setObjectName('metricCap')
            v = QLabel('—')
            v.setObjectName('metric')
            v.setTextInteractionFlags(Qt.TextSelectableByMouse)
            v.setMinimumWidth(62)
            grid.addWidget(c, 0, i)
            grid.addWidget(v, 1, i)
            grid.setColumnStretch(i, 1)
            self.values[key] = v
        body.addLayout(grid, 1)
        lay.addLayout(body)
        self.update_data(None, False)

    def update_data(self, r, connected):
        if connected:
            self.status.setText('● LIVE')
            self.status.setStyleSheet(
                f'color:{OK}; background:rgba(61,220,151,0.12); border:1px solid {OK};'
                'border-radius:9px; padding:1px 8px; font-size:11px; font-weight:800;')
        else:
            self.status.setText('● 연결 끊김')
            self.status.setStyleSheet(
                f'color:{MUTED}; background:rgba(139,155,176,0.1); border:1px solid {DIM};'
                'border-radius:9px; padding:1px 8px; font-size:11px; font-weight:800;')
        color = TEXT if connected else DIM
        if r is None or not r.has_pose:
            texts = dict.fromkeys(('x', 'y', 'heading', 'speed'), '—')
            self.dial.set_heading(None, False)
        else:
            deg = math.degrees(math.atan2(math.sin(r.yaw), math.cos(r.yaw)))
            texts = {
                'x': f'{_num(r.x):.2f}<span style="color:{DIM}; font-size:11px"> m</span>',
                'y': f'{_num(r.y):.2f}<span style="color:{DIM}; font-size:11px"> m</span>',
                'heading': f'{_num(deg):.0f}<span style="color:{DIM}; font-size:11px">°</span>',
                'speed': f'{_num(r.speed):.2f}'
                         f'<span style="color:{DIM}; font-size:11px"> m/s</span>',
            }
            self.dial.set_heading(r.yaw, connected)
        for key, lbl in self.values.items():
            lbl.setText(texts[key])
            lbl.setStyleSheet(f'color:{color};')


class StatusChip(QLabel):
    """상단 바의 작은 상태 표시 (점 + 글자)."""

    def __init__(self, text, parent=None):
        super().__init__(parent)
        self.base = text
        self.set_ok(False)

    def set_ok(self, ok, detail=''):
        color = OK if ok else DIM
        self.setText(f'<span style="color:{color}">●</span>&nbsp;{self.base}'
                     + (f'<span style="color:{MUTED}">&nbsp;{detail}</span>' if detail else ''))
        self.setTextFormat(Qt.RichText)
        self.setStyleSheet(f'background:{PANEL_2}; border:1px solid {BORDER};'
                           'border-radius:12px; padding:3px 10px; font-size:12px;')


# ---------------------------------------------------------------------------
# 메인 창
# ---------------------------------------------------------------------------
LOG_COLORS = (
    (('발견',), ERR),
    (('서버 없음', '거부', '응답 없음', '오류', '끊김', '정의되지 않은'), WARN),
    (('성공', '연결됨', '복구', '지도 수신'), OK),
    (('임무 상태',), ACCENT),
)


def _log_color(text):
    for words, color in LOG_COLORS:
        if any(w in text for w in words):
            return color
    return MUTED


class MainWindow(QMainWindow):

    def __init__(self, backend, victim_match_dist=1.0):
        super().__init__()
        app = QApplication.instance()
        if app is not None:
            apply_theme(app)
        self.backend = backend
        self.tracker = VictimTracker(victim_match_dist)
        self._shown_map_seq = 0
        self._shown_victims_seq = 0
        self._shown_state = object()
        self._connected = {rid: False for rid in ROBOT_IDS}
        self._ever_connected = {rid: False for rid in ROBOT_IDS}
        self._mission_t0 = None
        self._mission_t1 = None
        self.setWindowTitle('ARES 관제 UI')
        self.setStyleSheet(STYLE)
        self._build_ui()
        self._apply_initial_size()
        self.append_log(backend.now_text(), 'UI 시작 — 지도와 로봇 데이터를 기다리는 중')

    # ----- 화면 구성 ------------------------------------------------------
    def _build_header(self):
        header = QFrame()
        header.setObjectName('header')
        lay = QHBoxLayout(header)
        lay.setContentsMargins(16, 8, 16, 8)
        lay.setSpacing(10)
        logo = QLabel(f'<span style="color:{ACCENT}; font-size:20px; font-weight:900;'
                      f' letter-spacing:3px">ARES</span>'
                      f'<span style="color:{MUTED}; font-size:12px">&nbsp;&nbsp;'
                      '재난 현장 다중 로봇 구조 관제</span>')
        logo.setTextFormat(Qt.RichText)
        lay.addWidget(logo)
        lay.addStretch(1)
        self.chip_map = StatusChip('지도')
        self.chip_r = {rid: StatusChip(ROBOT_NAMES[rid]) for rid in ROBOT_IDS}
        lay.addWidget(self.chip_map)
        for rid in ROBOT_IDS:
            lay.addWidget(self.chip_r[rid])
        lay.addSpacing(12)
        el_cap = QLabel('임무 경과')
        el_cap.setObjectName('dim')
        lay.addWidget(el_cap)
        self.elapsed_label = QLabel('--:--')
        self.elapsed_label.setObjectName('clock')
        lay.addWidget(self.elapsed_label)
        lay.addSpacing(12)
        self.clock_label = QLabel('')
        self.clock_label.setObjectName('clock')
        lay.addWidget(self.clock_label)
        return header

    def _build_map_card(self):
        card, lay = _card()
        bar = QHBoxLayout()
        bar.setSpacing(8)
        title = QLabel('작전 지도')
        title.setObjectName('cardTitle')
        bar.addWidget(title)
        bar.addSpacing(10)
        legend = QLabel(
            f'<span style="color:{ROBOT_COLORS[1].name()}">▲</span> 1호기&nbsp;&nbsp;&nbsp;'
            f'<span style="color:{ROBOT_COLORS[2].name()}">▲</span> 2호기&nbsp;&nbsp;&nbsp;'
            f'<span style="color:{VICTIM_COLOR.name()}">●</span> 요구조자&nbsp;&nbsp;&nbsp;'
            f'<span style="color:{ROBOT_COLORS[1].name()}">━</span> 지나온 길&nbsp;&nbsp;&nbsp;'
            f'<span style="color:{MUTED}">┅</span> 계획 경로')
        legend.setTextFormat(Qt.RichText)
        legend.setStyleSheet(f'color:{MUTED}; font-size:12px;')
        bar.addWidget(legend)
        bar.addStretch(1)
        self.map_view = MapView()
        for text, tip, slot in (
            ('－', '축소', lambda: self.map_view.zoom(1 / 1.25)),
            ('＋', '확대', lambda: self.map_view.zoom(1.25)),
            ('전체 보기', '지도 전체가 보이도록 맞춤 (더블클릭도 동일)', self.map_view.fit_view),
        ):
            b = QPushButton(text)
            b.setObjectName('tool')
            b.setToolTip(tip)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(slot)
            bar.addWidget(b)
        lay.addLayout(bar)
        lay.addWidget(self.map_view, 1)
        hint = QLabel('휠 확대/축소 · 드래그 이동 · 더블클릭 전체 보기')
        hint.setObjectName('dim')
        lay.addWidget(hint)
        return card

    def _build_mission_card(self):
        card, lay = _card('임무')
        self.state_label = QLabel()
        self.state_label.setMinimumHeight(40)
        lay.addWidget(self.state_label)
        self.state_code = QLabel()
        self.state_code.setObjectName('muted')
        lay.addWidget(self.state_code)
        lay.addSpacing(4)
        self.step_bar = StepBar()
        lay.addWidget(self.step_bar)
        btns = QHBoxLayout()
        btns.setSpacing(10)
        self.start_btn = QPushButton('▶  출동')
        self.start_btn.setObjectName('startBtn')
        self.stop_btn = QPushButton('■  정지')
        self.stop_btn.setObjectName('stopBtn')
        for btn in (self.start_btn, self.stop_btn):
            btn.setMinimumHeight(48)
            btn.setCursor(Qt.PointingHandCursor)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            btns.addWidget(btn)
        self.start_btn.clicked.connect(lambda: self.backend.request('start'))
        self.stop_btn.clicked.connect(lambda: self.backend.request('stop'))
        lay.addLayout(btns)
        return card

    def _build_victim_card(self):
        card, lay = _card()
        head = QHBoxLayout()
        t = QLabel('요구조자')
        t.setObjectName('cardTitle')
        head.addWidget(t)
        head.addStretch(1)
        self.victim_count = QLabel()
        head.addWidget(self.victim_count)
        lay.addLayout(head)
        self.victim_table = QTableWidget(0, 4)
        self.victim_table.setHorizontalHeaderLabels(['#', 'X (m)', 'Y (m)', '처음 발견'])
        self.victim_table.verticalHeader().setVisible(False)
        self.victim_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.victim_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.victim_table.setShowGrid(False)
        self.victim_table.setAlternatingRowColors(True)
        self.victim_table.setFocusPolicy(Qt.NoFocus)
        header = self.victim_table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.Stretch)
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.victim_table.setMinimumHeight(72)
        lay.addWidget(self.victim_table, 1)
        self._set_victim_count(0)
        return card

    def _build_log_card(self):
        card, lay = _card('이벤트 로그')
        lay.setContentsMargins(14, 10, 14, 12)
        self.log = QPlainTextEdit()
        self.log.setObjectName('log')
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1000)
        self.log.setMinimumHeight(60)
        lay.addWidget(self.log)
        return card

    def _build_ui(self):
        root = QWidget()
        root.setObjectName('root')
        rl = QVBoxLayout(root)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.setSpacing(0)
        rl.addWidget(self._build_header())

        body = QWidget()
        bl = QVBoxLayout(body)
        bl.setContentsMargins(10, 10, 10, 10)
        bl.setSpacing(0)

        right = QWidget()
        right.setObjectName('rightPanel')
        rlay = QVBoxLayout(right)
        rlay.setContentsMargins(0, 0, 4, 0)
        rlay.setSpacing(10)
        rlay.addWidget(self._build_mission_card())
        cards = QVBoxLayout()
        cards.setSpacing(10)
        self.cards = {rid: RobotCard(rid) for rid in ROBOT_IDS}
        for rid in ROBOT_IDS:
            cards.addWidget(self.cards[rid])
        rlay.addLayout(cards)
        rlay.addWidget(self._build_victim_card(), 1)

        scroll = QScrollArea()
        scroll.setWidget(right)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.viewport().setAutoFillBackground(False)
        scroll.setMinimumWidth(360)

        self.h_split = QSplitter(Qt.Horizontal)
        self.h_split.setHandleWidth(10)
        self.h_split.addWidget(self._build_map_card())
        self.h_split.addWidget(scroll)
        self.h_split.setStretchFactor(0, 3)
        self.h_split.setStretchFactor(1, 1)
        self.h_split.setChildrenCollapsible(False)

        self.v_split = QSplitter(Qt.Vertical)
        self.v_split.setHandleWidth(10)
        self.v_split.addWidget(self.h_split)
        self.v_split.addWidget(self._build_log_card())
        self.v_split.setStretchFactor(0, 4)
        self.v_split.setStretchFactor(1, 1)
        self.v_split.setChildrenCollapsible(False)
        bl.addWidget(self.v_split)
        rl.addWidget(body, 1)
        self.setCentralWidget(root)
        self._show_state(None)

    def _apply_initial_size(self):
        self.setMinimumSize(860, 560)
        w, h = 1400, 850
        screen = QApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            w = min(w, int(avail.width() * 0.95))
            h = min(h, int(avail.height() * 0.92))
        self.resize(w, h)
        self.h_split.setSizes([int(w * 0.67), int(w * 0.33)])
        self._sized = False

    def showEvent(self, event):
        super().showEvent(event)
        if not self._sized:
            # 실제 창 높이가 정해진 뒤에 로그 영역을 150 px 로 맞춘다
            self._sized = True
            total = sum(self.v_split.sizes())
            self.v_split.setSizes([max(total - 150, 200), 150])

    # ----- 갱신 (10 Hz) ---------------------------------------------------
    def refresh(self):
        b = self.backend
        b.poll()
        for stamp, text in b.pop_events():
            self.append_log(stamp, text)

        if b.map_seq != self._shown_map_seq:
            self._shown_map_seq = b.map_seq
            self._update_map(b.map_msg)

        now = time.monotonic()
        for rid in ROBOT_IDS:
            r = b.robots[rid]
            conn = r.is_connected(now, b.odom_timeout)
            if conn != self._connected[rid]:
                name = ROBOT_NAMES[rid]
                if conn and not self._ever_connected[rid]:
                    self.append_log(b.now_text(), f'{name} 연결됨')
                elif conn:
                    self.append_log(b.now_text(), f'{name} 연결 복구')
                else:
                    self.append_log(
                        b.now_text(),
                        f'{name} 연결 끊김 (odom {b.odom_timeout:g}초 이상 없음)')
                self._connected[rid] = conn
                self._ever_connected[rid] |= conn
            self.cards[rid].update_data(r, conn)
            self.chip_r[rid].set_ok(conn)

        if b.victims_seq != self._shown_victims_seq:
            self._shown_victims_seq = b.victims_seq
            stamp = b.now_text()
            for v in self.tracker.update(b.victim_positions, stamp):
                self.append_log(stamp, f'요구조자 #{v.vid} 발견 '
                                       f'(x={v.x:.2f}, y={v.y:.2f})')
            self._update_victim_table()

        if b.mission_state != self._shown_state:
            self._shown_state = b.mission_state
            self._show_state(b.mission_state)
            self._track_elapsed(b.mission_state, now)

        self._update_clocks(now)
        self.map_view.set_overlays(b.robots, dict(self._connected),
                                   list(self.tracker.victims))

    def _track_elapsed(self, state, now):
        if state in (None, ms.IDLE, ms.ERROR):
            return
        if state == ms.DISPATCH_R1 and (self._mission_t0 is None
                                        or self._mission_t1 is not None):
            self._mission_t0, self._mission_t1 = now, None
        elif self._mission_t0 is None:
            self._mission_t0 = now
        if state == ms.DONE and self._mission_t1 is None:
            self._mission_t1 = now

    def _update_clocks(self, now):
        self.clock_label.setText(self.backend.now_text())
        if self._mission_t0 is None:
            self.elapsed_label.setText('--:--')
        else:
            sec = int((self._mission_t1 or now) - self._mission_t0)
            self.elapsed_label.setText(f'{sec // 60:02d}:{sec % 60:02d}')

    def _update_map(self, msg):
        info = msg.info
        w, h = int(info.width), int(info.height)
        try:
            gray = occupancy_to_gray8(msg.data, w, h)
        except ValueError as exc:
            self.append_log(self.backend.now_text(), f'지도 오류: {exc}')
            return
        q = info.origin.orientation
        geom = MapGeometry(
            origin_x=info.origin.position.x,
            origin_y=info.origin.position.y,
            resolution=info.resolution,
            width=w,
            height=h,
            origin_yaw=yaw_from_quaternion(q.x, q.y, q.z, q.w),
        )
        image = QImage(gray, w, h, w, QImage.Format_Indexed8).copy()
        image.setColorTable(_MAP_COLOR_TABLE)
        first = self.map_view.image is None
        self.map_view.set_map(geom, image)
        if first:
            self.map_view.fit_view()
        self.chip_map.set_ok(True, f'{w * info.resolution:g}×{h * info.resolution:g} m')
        self.append_log(
            self.backend.now_text(),
            f'지도 수신: {w}x{h} 칸, {info.resolution:g} m/칸, '
            f'{w * info.resolution:g} x {h * info.resolution:g} m, '
            f'origin ({geom.origin_x:g}, {geom.origin_y:g})')

    def _set_victim_count(self, n):
        color = ERR if n else DIM
        self.victim_count.setText(f'{n}명')
        self.victim_count.setStyleSheet(
            f'color:{color}; border:1px solid {color}; border-radius:9px;'
            'padding:0 8px; font-size:11px; font-weight:800;')

    def _update_victim_table(self):
        victims = self.tracker.victims
        t = self.victim_table
        t.setRowCount(len(victims))
        for row, v in enumerate(victims):
            cells = (str(v.vid), f'{_num(v.x):.2f}', f'{_num(v.y):.2f}', v.first_seen)
            for col, text in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                if col == 0:
                    item.setForeground(VICTIM_COLOR)
                    item.setFont(_font(10, QFont.Black))
                t.setItem(row, col, item)
        self._set_victim_count(len(victims))

    def _show_state(self, state):
        if state is None:
            text, code, color = '수신 없음', '/mission/state 대기 중', DIM
        else:
            text = ms.label_of(state)
            phase = ms.phase_of(state)
            code = state if ms.is_valid(state) else f'{state} · 정의되지 않은 상태'
            if phase:
                code += f'  ·  {phase}/4 단계 {ms.PHASE_LABELS[phase]}'
            color = STATE_COLORS.get(state, DEFAULT_STATE_COLOR)
        self.state_label.setText(f'<span style="color:{color}">●</span>&nbsp;{text}')
        self.state_label.setTextFormat(Qt.RichText)
        self.state_label.setStyleSheet(f'color:{TEXT}; font-size:26px; font-weight:900;')
        self.state_code.setText(code)
        self.step_bar.set_state(state)

    def append_log(self, stamp, text):
        color = _log_color(text)
        self.log.appendHtml(
            f'<span style="color:{DIM}">{html.escape(stamp)}</span>&nbsp;&nbsp;'
            f'<span style="color:{color}">{html.escape(text)}</span>')
