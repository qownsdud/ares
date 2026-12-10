"""ARES 관제 UI 화면 (PyQt5 위젯).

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

import math
import time

from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QAbstractItemView, QApplication, QFrame, QGridLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QMainWindow, QPlainTextEdit,
    QPushButton, QScrollArea, QSizePolicy, QSplitter, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from ares_ui import mission_states as ms
from ares_ui.map_geometry import (
    DEFAULT_GEOMETRY, MapGeometry, occupancy_to_gray8, yaw_from_quaternion,
)
from ares_ui.ui_model import VictimTracker

ROBOT_IDS = (1, 2)
ROBOT_COLORS = {1: QColor('#1e88e5'), 2: QColor('#ef6c00')}
ROBOT_NAMES = {1: '1호기 (정찰)', 2: '2호기 (지원)'}
VICTIM_COLOR = QColor('#e53935')
OFFLINE_COLOR = QColor('#9e9e9e')
ONLINE_COLOR = QColor('#2e7d32')

STATE_COLORS = {
    ms.IDLE: '#616161',
    ms.DONE: '#2e7d32',
    ms.ERROR: '#c62828',
    ms.VICTIM_FOUND: '#c62828',
}
DEFAULT_STATE_COLOR = '#1565c0'


def _num(value):
    """표시 반올림 후 -0.00 이 되지 않도록."""
    return 0.0 if abs(value) < 0.005 else value


def _bold(point_size=None):
    f = QFont()
    f.setBold(True)
    if point_size:
        f.setPointSizeF(point_size)
    return f


# ---------------------------------------------------------------------------
# 지도 뷰
# ---------------------------------------------------------------------------
class MapView(QWidget):
    """OccupancyGrid 와 로봇/경로/요구조자를 그리는 확대·이동 가능한 뷰."""

    cursor_world_changed = pyqtSignal(object)   # (x, y) 또는 None

    MIN_SCALE = 0.02
    MAX_SCALE = 200.0
    ARROW_SIZE = 26.0

    def __init__(self, parent=None):
        super().__init__(parent)
        self.map_geom = DEFAULT_GEOMETRY
        self.image = None
        self.scale = 1.0
        self.offset = QPointF(0.0, 0.0)
        self.auto_fit = True
        self._drag_last = None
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
        margin = 12
        g = self.map_geom
        avail_w = max(self.width() - 2 * margin, 10)
        avail_h = max(self.height() - 2 * margin, 10)
        self.scale = min(avail_w / g.width, avail_h / g.height)
        self.offset = QPointF((self.width() - g.width * self.scale) / 2.0,
                              (self.height() - g.height * self.scale) / 2.0)
        self.update()

    # ----- 입력 -----------------------------------------------------------
    def resizeEvent(self, event):
        if self.auto_fit:
            self.fit_view()
        super().resizeEvent(event)

    def wheelEvent(self, event):
        dy = event.angleDelta().y()
        if dy == 0:
            return
        new_scale = self.scale * (1.0015 ** dy)     # 휠 한 칸(120) ≈ 1.2배
        new_scale = min(max(new_scale, self.MIN_SCALE), self.MAX_SCALE)
        factor = new_scale / self.scale
        pos = event.pos()
        self.offset = QPointF(pos.x() - (pos.x() - self.offset.x()) * factor,
                              pos.y() - (pos.y() - self.offset.y()) * factor)
        self.scale = new_scale
        self.auto_fit = False
        self.update()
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
            self.update()
        self.cursor_world_changed.emit(self.screen_to_world(event.pos()))

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._drag_last = None
            self.unsetCursor()

    def mouseDoubleClickEvent(self, event):
        self.fit_view()

    def leaveEvent(self, event):
        self.cursor_world_changed.emit(None)
        super().leaveEvent(event)

    # ----- 그리기 ---------------------------------------------------------
    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor('#37474f'))
        g = self.map_geom
        img_rect = QRectF(self.offset.x(), self.offset.y(),
                          g.width * self.scale, g.height * self.scale)
        if self.image is not None:
            p.setRenderHint(QPainter.SmoothPixmapTransform, self.scale < 1.0)
            p.drawImage(img_rect, self.image)
        else:
            p.fillRect(img_rect, QColor('#fafafa'))
            self._draw_grid(p)

        p.setRenderHint(QPainter.Antialiasing, True)
        r1 = self.robots.get(1)
        if r1 is not None and len(r1.trail) >= 2:
            c = QColor(ROBOT_COLORS[1])
            c.setAlpha(150)
            self._draw_path(p, r1.trail, c, 3.0, Qt.SolidLine)
        for rid in ROBOT_IDS:
            r = self.robots.get(rid)
            if r is not None and len(r.plan) >= 2:
                self._draw_path(p, r.plan, ROBOT_COLORS[rid], 2.0, Qt.DashLine)
        for v in self.victims:
            self._draw_victim(p, v)
        for rid in ROBOT_IDS:
            r = self.robots.get(rid)
            if r is not None and r.has_pose:
                self._draw_robot(p, rid, r, self.connected.get(rid, False))
        self._draw_scale_bar(p)
        if self.image is None:
            p.setPen(QColor('#455a64'))
            p.setFont(_bold(11))
            p.drawText(img_rect.adjusted(10, 8, -10, -8),
                       Qt.AlignTop | Qt.AlignLeft,
                       '지도(/map) 수신 대기 중 — 1 m 격자 표시')
        p.end()

    def _draw_grid(self, p):
        xmin, ymin, xmax, ymax = self.map_geom.world_bounds()
        px_per_m = self.scale / self.map_geom.resolution
        step = 1 if px_per_m >= 6 else 5
        minor = QPen(QColor('#e0e0e0'), 1)
        major = QPen(QColor('#bdbdbd'), 1)
        axis = QPen(QColor('#78909c'), 1.5)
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

    def _draw_path(self, p, points, color, width, style):
        pen = QPen(color, width, style)
        pen.setCapStyle(Qt.RoundCap)
        pen.setJoinStyle(Qt.RoundJoin)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        p.drawPolyline(QPolygonF([self.world_to_screen(x, y) for x, y in points]))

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
        poly = QPolygonF([
            c + d * (0.6 * L),
            c - d * (0.4 * L) + perp * (0.38 * L),
            c - d * (0.15 * L),
            c - d * (0.4 * L) - perp * (0.38 * L),
        ])
        color = ROBOT_COLORS[rid] if connected else OFFLINE_COLOR
        p.setPen(QPen(Qt.white, 2))
        p.setBrush(color)
        p.drawPolygon(poly)
        text = f'{rid}호기'
        p.setFont(_bold(9))
        fm = p.fontMetrics()
        # 두 로봇이 붙어 있어도 겹치지 않게 1호기는 위, 2호기는 아래에 이름을 단다
        dy_label = -26 if rid == 1 else 10
        rect = QRectF(c.x() + 14, c.y() + dy_label, fm.horizontalAdvance(text) + 8,
                      fm.height() + 2)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(255, 255, 255, 210))
        p.drawRoundedRect(rect, 3, 3)
        p.setPen(color.darker(130))
        p.drawText(rect, Qt.AlignCenter, text)

    def _draw_victim(self, p, v):
        c = self.world_to_screen(v.x, v.y)
        p.setPen(QPen(Qt.white, 2))
        p.setBrush(VICTIM_COLOR)
        p.drawEllipse(c, 11, 11)
        p.setPen(Qt.white)
        p.setFont(_bold(9))
        p.drawText(QRectF(c.x() - 11, c.y() - 11, 22, 22), Qt.AlignCenter, str(v.vid))

    def _draw_scale_bar(self, p):
        px_per_m = self.scale / self.map_geom.resolution
        if px_per_m <= 0:
            return
        length_m = 1.0
        for cand in (0.5, 1, 2, 5, 10, 20, 50, 100):
            length_m = cand
            if cand * px_per_m >= 60:
                break
        length_px = length_m * px_per_m
        x0, y0 = 14, self.height() - 16
        p.setRenderHint(QPainter.Antialiasing, False)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(255, 255, 255, 200))
        p.drawRect(QRectF(x0 - 6, y0 - 20, length_px + 12, 28))
        p.setPen(QPen(QColor('#212121'), 2))
        p.drawLine(QPointF(x0, y0), QPointF(x0 + length_px, y0))
        p.drawLine(QPointF(x0, y0 - 5), QPointF(x0, y0))
        p.drawLine(QPointF(x0 + length_px, y0 - 5), QPointF(x0 + length_px, y0))
        p.setFont(QFont())
        p.drawText(QRectF(x0, y0 - 20, length_px, 14), Qt.AlignCenter,
                   f'{length_m:g} m')


# ---------------------------------------------------------------------------
# 오른쪽 패널 위젯
# ---------------------------------------------------------------------------
class StepBar(QWidget):
    """1~4 단계 진행 표시줄."""

    STYLE_DONE = ('background:#66bb6a; color:white; border-radius:4px;'
                  'padding:4px;')
    STYLE_CURRENT = ('background:#ff9800; color:white; border-radius:4px;'
                     'padding:4px; font-weight:bold; border:2px solid #e65100;')
    STYLE_TODO = ('background:#eceff1; color:#90a4ae; border-radius:4px;'
                  'padding:4px;')

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(4)
        self.labels = {}
        for phase, name in ms.PHASE_LABELS.items():
            lbl = QLabel(f'{phase}. {name}')
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setWordWrap(True)
            lbl.setMinimumHeight(36)
            lbl.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
            lay.addWidget(lbl)
            self.labels[phase] = lbl
        self.set_state(None)

    def set_state(self, state):
        current = ms.phase_of(state)
        done_all = state == ms.DONE
        for phase, lbl in self.labels.items():
            if done_all or (current is not None and phase < current):
                lbl.setStyleSheet(self.STYLE_DONE)
            elif phase == current:
                lbl.setStyleSheet(self.STYLE_CURRENT)
            else:
                lbl.setStyleSheet(self.STYLE_TODO)


class RobotCard(QGroupBox):
    """로봇 한 대의 연결 상태와 자세."""

    FIELDS = (('x', 'x'), ('y', 'y'), ('heading', '방향'), ('speed', '선속도'))

    def __init__(self, rid, parent=None):
        super().__init__(ROBOT_NAMES[rid], parent)
        color = ROBOT_COLORS[rid].name()
        self.setStyleSheet(
            'QGroupBox { border: 2px solid %s; border-radius: 6px;'
            ' margin-top: 12px; font-weight: bold; }'
            'QGroupBox::title { subcontrol-origin: margin; left: 8px;'
            ' padding: 0 4px; color: %s; }' % (color, color))
        grid = QGridLayout(self)
        grid.setContentsMargins(10, 14, 10, 8)
        grid.setVerticalSpacing(3)
        self.status = QLabel()
        self.status.setFont(_bold())
        grid.addWidget(self.status, 0, 0, 1, 2)
        self.values = {}
        for row, (key, name) in enumerate(self.FIELDS, start=1):
            k = QLabel(name)
            k.setStyleSheet('color:#607d8b; font-weight:normal;')
            v = QLabel('-')
            v.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            v.setStyleSheet('font-weight:normal;')
            v.setTextInteractionFlags(Qt.TextSelectableByMouse)
            grid.addWidget(k, row, 0)
            grid.addWidget(v, row, 1)
            self.values[key] = v
        grid.setColumnStretch(1, 1)
        self.update_data(None, False)

    def update_data(self, r, connected):
        if connected:
            self.status.setText('● 연결됨')
            self.status.setStyleSheet('color:%s;' % ONLINE_COLOR.name())
        else:
            self.status.setText('● 연결 끊김')
            self.status.setStyleSheet('color:%s;' % OFFLINE_COLOR.name())
        value_style = 'font-weight:normal; color:%s;' % (
            '#212121' if connected else OFFLINE_COLOR.name())
        if r is None or not r.has_pose:
            texts = {'x': '-', 'y': '-', 'heading': '-', 'speed': '-'}
        else:
            deg = math.degrees(math.atan2(math.sin(r.yaw), math.cos(r.yaw)))
            texts = {
                'x': f'{_num(r.x):7.2f} m',
                'y': f'{_num(r.y):7.2f} m',
                'heading': f'{_num(deg):6.1f}°',
                'speed': f'{_num(r.speed):5.2f} m/s',
            }
        for key, lbl in self.values.items():
            lbl.setText(texts[key])
            lbl.setStyleSheet(value_style)


# ---------------------------------------------------------------------------
# 메인 창
# ---------------------------------------------------------------------------
class MainWindow(QMainWindow):

    def __init__(self, backend, victim_match_dist=1.0):
        super().__init__()
        self.backend = backend
        self.tracker = VictimTracker(victim_match_dist)
        self._shown_map_seq = 0
        self._shown_victims_seq = 0
        self._shown_state = object()
        self._connected = {rid: False for rid in ROBOT_IDS}
        self._ever_connected = {rid: False for rid in ROBOT_IDS}
        self.setWindowTitle('ARES 관제 UI')
        self._build_ui()
        self._apply_initial_size()
        self.append_log(backend.now_text(), 'UI 시작 — 지도와 로봇 데이터를 기다리는 중')

    # ----- 화면 구성 ------------------------------------------------------
    def _build_ui(self):
        # 왼쪽: 지도
        map_panel = QWidget()
        mlay = QVBoxLayout(map_panel)
        mlay.setContentsMargins(4, 4, 4, 4)
        mlay.setSpacing(4)
        bar = QHBoxLayout()
        title = QLabel('지도')
        title.setFont(_bold(12))
        bar.addWidget(title)
        bar.addSpacing(8)
        legend = QLabel(
            '<span style="color:%s">■ 1호기</span>&nbsp;&nbsp;'
            '<span style="color:%s">■ 2호기</span>&nbsp;&nbsp;'
            '<span style="color:%s">● 요구조자</span>&nbsp;&nbsp;'
            '<span style="color:#607d8b">— 지나온 길 (trail)&nbsp;&nbsp;'
            '- - 계획 경로 (plan)</span>'
            % (ROBOT_COLORS[1].name(), ROBOT_COLORS[2].name(), VICTIM_COLOR.name()))
        legend.setTextFormat(Qt.RichText)
        bar.addWidget(legend)
        bar.addStretch(1)
        self.cursor_label = QLabel('')
        self.cursor_label.setStyleSheet('color:#607d8b;')
        self.cursor_label.setMinimumWidth(150)
        bar.addWidget(self.cursor_label)
        fit_btn = QPushButton('전체 보기')
        fit_btn.setToolTip('지도 전체가 보이도록 맞춥니다 (지도 더블클릭도 동일)')
        bar.addWidget(fit_btn)
        mlay.addLayout(bar)
        self.map_view = MapView()
        mlay.addWidget(self.map_view, 1)
        hint = QLabel('휠: 확대/축소 · 드래그: 이동 · 더블클릭: 전체 보기')
        hint.setStyleSheet('color:#90a4ae;')
        mlay.addWidget(hint)
        fit_btn.clicked.connect(self.map_view.fit_view)
        self.map_view.cursor_world_changed.connect(self._on_cursor)

        # 오른쪽: 제어 / 로봇 / 요구조자
        right = QWidget()
        rlay = QVBoxLayout(right)
        rlay.setContentsMargins(6, 6, 6, 6)
        rlay.setSpacing(8)

        ctrl = QGroupBox('임무 제어')
        clay = QVBoxLayout(ctrl)
        btns = QHBoxLayout()
        self.start_btn = QPushButton('출동')
        self.stop_btn = QPushButton('정지')
        for btn, bg, dark in ((self.start_btn, '#2e7d32', '#1b5e20'),
                              (self.stop_btn, '#c62828', '#8e0000')):
            btn.setMinimumHeight(46)
            btn.setFont(_bold(14))
            btn.setStyleSheet(
                'QPushButton { background:%s; color:white; border-radius:6px; }'
                'QPushButton:pressed { background:%s; }' % (bg, dark))
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            btns.addWidget(btn)
        self.start_btn.clicked.connect(lambda: self.backend.request('start'))
        self.stop_btn.clicked.connect(lambda: self.backend.request('stop'))
        clay.addLayout(btns)
        cap = QLabel('현재 임무 상태')
        cap.setStyleSheet('color:#607d8b;')
        clay.addWidget(cap)
        self.state_label = QLabel()
        self.state_label.setFont(_bold(22))
        self.state_label.setAlignment(Qt.AlignCenter)
        self.state_label.setMinimumHeight(48)
        clay.addWidget(self.state_label)
        self.state_code = QLabel()
        self.state_code.setAlignment(Qt.AlignCenter)
        self.state_code.setStyleSheet('color:#90a4ae;')
        clay.addWidget(self.state_code)
        self.step_bar = StepBar()
        clay.addWidget(self.step_bar)
        rlay.addWidget(ctrl)

        cards = QHBoxLayout()
        cards.setSpacing(6)
        self.cards = {rid: RobotCard(rid) for rid in ROBOT_IDS}
        for rid in ROBOT_IDS:
            cards.addWidget(self.cards[rid])
        rlay.addLayout(cards)

        vbox = QGroupBox('요구조자')
        vlay = QVBoxLayout(vbox)
        self.victim_table = QTableWidget(0, 4)
        self.victim_table.setHorizontalHeaderLabels(
            ['번호', 'x (m)', 'y (m)', '처음 발견 시각'])
        self.victim_table.verticalHeader().setVisible(False)
        self.victim_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.victim_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        header = self.victim_table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.Stretch)
        self.victim_table.setMinimumHeight(110)
        vlay.addWidget(self.victim_table)
        rlay.addWidget(vbox, 1)

        scroll = QScrollArea()
        scroll.setWidget(right)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        scroll.setMinimumWidth(340)

        # 아래: 이벤트 로그
        log_box = QGroupBox('이벤트 로그')
        llay = QVBoxLayout(log_box)
        llay.setContentsMargins(6, 4, 6, 6)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1000)
        self.log.setMinimumHeight(60)
        llay.addWidget(self.log)

        self.h_split = QSplitter(Qt.Horizontal)
        self.h_split.addWidget(map_panel)
        self.h_split.addWidget(scroll)
        self.h_split.setStretchFactor(0, 3)
        self.h_split.setStretchFactor(1, 1)
        self.h_split.setChildrenCollapsible(False)

        self.v_split = QSplitter(Qt.Vertical)
        self.v_split.addWidget(self.h_split)
        self.v_split.addWidget(log_box)
        self.v_split.setStretchFactor(0, 4)
        self.v_split.setStretchFactor(1, 1)
        self.v_split.setChildrenCollapsible(False)
        self.setCentralWidget(self.v_split)
        self._show_state(None)

    def _apply_initial_size(self):
        self.setMinimumSize(800, 520)
        w, h = 1400, 850
        screen = QApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            w = min(w, int(avail.width() * 0.95))
            h = min(h, int(avail.height() * 0.92))
        self.resize(w, h)
        self.h_split.setSizes([int(w * 0.68), int(w * 0.32)])
        self._sized = False

    def showEvent(self, event):
        super().showEvent(event)
        if not self._sized:
            # 실제 창 높이가 정해진 뒤에 로그 영역을 140 px 로 맞춘다
            self._sized = True
            total = sum(self.v_split.sizes())
            self.v_split.setSizes([max(total - 140, 200), 140])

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
                name = ROBOT_NAMES[rid].split()[0]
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

        self.map_view.set_overlays(b.robots, dict(self._connected),
                                   list(self.tracker.victims))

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
        image = QImage(gray, w, h, w, QImage.Format_Grayscale8).copy()
        first = self.map_view.image is None
        self.map_view.set_map(geom, image)
        if first:
            self.map_view.fit_view()
        self.append_log(
            self.backend.now_text(),
            f'지도 수신: {w}x{h} 칸, {info.resolution:g} m/칸, '
            f'{w * info.resolution:g} x {h * info.resolution:g} m, '
            f'origin ({geom.origin_x:g}, {geom.origin_y:g})')

    def _update_victim_table(self):
        victims = self.tracker.victims
        t = self.victim_table
        t.setRowCount(len(victims))
        for row, v in enumerate(victims):
            cells = (str(v.vid), f'{_num(v.x):.2f}', f'{_num(v.y):.2f}', v.first_seen)
            for col, text in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                t.setItem(row, col, item)

    def _show_state(self, state):
        if state is None:
            self.state_label.setText('수신 없음')
            self.state_code.setText('/mission/state 대기 중')
            color = '#9e9e9e'
        else:
            self.state_label.setText(ms.label_of(state))
            self.state_code.setText(state if ms.is_valid(state)
                                    else f'{state} (정의되지 않은 상태)')
            color = STATE_COLORS.get(state, DEFAULT_STATE_COLOR)
        self.state_label.setStyleSheet(
            'color:%s; background:#f5f5f5; border-radius:6px;' % color)
        self.step_bar.set_state(state)

    def _on_cursor(self, xy):
        if xy is None:
            self.cursor_label.setText('')
        else:
            self.cursor_label.setText(f'x {xy[0]:7.2f}  y {xy[1]:7.2f} m')

    def append_log(self, stamp, text):
        self.log.appendPlainText(f'[{stamp}] {text}')
