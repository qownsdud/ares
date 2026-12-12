"""ui_mock 의 고정 시나리오 (랜덤 없음, 항상 같은 결과).

ROS 에 의존하지 않는다. ui_mock 노드는 일정 주기로 step(dt) 를 부르고
결과(로봇 자세, plan, trail, 요구조자, 임무 상태)를 토픽으로 내보낸다.

시나리오
1. 1호기가 탐색 지점 1 → 2 → 3 을 직선 보간으로 이동 (DISPATCH_R1 → SEARCHING)
2. 지점 2 에서 요구조자 발견 (VICTIM_FOUND)
3. 2호기가 1호기 trail 을 따라 요구조자 옆까지 이동 (DISPATCH_R2),
   도착 후 2초 정지 = 물자 내려놓기 (DELIVERING). 그동안 1호기는 지점 3 탐색.
4. 두 로봇이 시작점으로 복귀 (RETURNING) → DONE

수동 목표 (set_goal: 웹의 "목표 지정" → /robot1/goal_pose)
- UI 확인용 가짜 동작: 1호기가 목표까지 **직선**으로 가서 목표 방향으로 돈다.
  경로 계획은 하지 않으므로 벽을 무시한다 (실제 경로 계획은 별도 노드 담당).
- 시나리오 진행 중이면 시나리오를 중단한다 (임무 상태 IDLE).
- 정지(stop) 하면 그 자리에서 멈춘다. 이후 출동하면 시나리오를 처음부터 한다.
"""

from collections import deque
import math

from ares_ui import mission_states as ms

# ---------------------------------------------------------------------------
# 시나리오 상수 (map 좌표, m)
# ---------------------------------------------------------------------------
START_R1 = (-18.0, 0.0)          # 1호기 시작점 (복도 서쪽 끝)
START_R2 = (-18.0, -0.8)         # 2호기 대기 위치

# 탐색 지점 3곳 (방문 순서)
SEARCH_POINTS = (
    (-10.0, 5.0),    # 지점 1: 북서 방
    (10.0, -5.0),    # 지점 2: 남동 방 (요구조자 근처)
    (10.0, 5.0),     # 지점 3: 북동 방
)

# 각 탐색 지점으로 가기 전 거치는 경유점. 직선 보간이 벽을 뚫지 않도록
# 복도의 문 앞을 지나게 한다. SEARCH_POINTS 와 같은 길이여야 한다.
VIA_POINTS = (
    ((-10.0, 0.0),),                  # 시작 → 지점 1
    ((-10.0, 0.0), (10.0, 0.0)),      # 지점 1 → 지점 2
    (),                               # 지점 2 → 지점 3 (x=10 문 두 개 통과)
)
RETURN_VIA = ((10.0, 0.0),)           # 마지막 지점 → 시작점

VICTIM_POSITIONS = ((11.5, -6.2),)    # 실제 요구조자 위치 (1명)
DETECT_RANGE = 3.0                    # 탐색 지점에서 이 거리 안이면 발견

DEFAULT_SPEED = 0.5                   # m/s
SCAN_TIME = 1.0                       # 탐색 지점 도착 후 둘러보는 시간 [s]
VICTIM_HOLD_TIME = 2.0                # VICTIM_FOUND 유지 시간 [s]
DELIVER_TIME = 2.0                    # 물자 내려놓기 정지 시간 [s]
R2_RETURN_DELAY = 6.0                 # 2호기 복귀 출발 지연 (1호기와 겹치지 않게)
VICTIM_STANDOFF = 0.8                 # 2호기가 멈추는 요구조자와의 거리 [m]
TRAIL_SPACING = 0.2                   # trail 기록 간격 [m]
LOOP_CUT_DIST = 0.5                   # trail 의 되돌아온 구간을 잘라낼 거리 [m]
TURN_RATE = 1.5                       # 수동 목표 도착 후 제자리 회전 속도 [rad/s]


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def remove_loops(points, eps=LOOP_CUT_DIST):
    """경로에서 갔다가 되돌아온 구간(막다른 방 들르기 등)을 잘라낸다.

    각 점에서 eps 안으로 다시 돌아오는 가장 마지막 점으로 건너뛴다.
    """
    pts = list(points)
    out = []
    i = 0
    n = len(pts)
    while i < n:
        out.append(pts[i])
        nxt = i + 1
        for j in range(n - 1, i + 1, -1):
            if _dist(pts[i], pts[j]) < eps:
                nxt = j + 1 if j > i + 1 else i + 1
                break
        i = nxt
    if pts and out[-1] != pts[-1]:
        out.append(pts[-1])
    return out


class Mover:
    """경유점을 일정 속도로 직선 보간하며 따라가는 로봇."""

    def __init__(self, x, y, yaw=0.0):
        self.x = x
        self.y = y
        self.yaw = yaw
        self.v = 0.0
        self.route = deque()

    @property
    def position(self):
        return self.x, self.y

    @property
    def moving(self):
        return bool(self.route)

    def set_route(self, points):
        self.route = deque(points)

    def step(self, dt, speed):
        budget = speed * dt
        remaining = budget
        while remaining > 1e-12 and self.route:
            tx, ty = self.route[0]
            dx = tx - self.x
            dy = ty - self.y
            d = math.hypot(dx, dy)
            if d < 1e-9:
                self.route.popleft()
                continue
            self.yaw = math.atan2(dy, dx)
            if d <= remaining:
                self.x, self.y = tx, ty
                remaining -= d
                self.route.popleft()
            else:
                self.x += dx / d * remaining
                self.y += dy / d * remaining
                remaining = 0.0
        self.v = (budget - remaining) / dt if dt > 0.0 else 0.0

    def plan(self):
        """현재 위치부터 남은 경유점까지. 정지 중이면 빈 목록."""
        if not self.route:
            return []
        return [self.position] + list(self.route)


class MockScenario:
    """고정 시나리오 상태 기계."""

    def __init__(self, speed=DEFAULT_SPEED):
        if speed <= 0.0:
            raise ValueError('speed must be positive')
        self.speed = speed
        self.reset()

    # ------------------------------------------------------------------
    # 외부 인터페이스
    # ------------------------------------------------------------------
    def reset(self):
        self.r1 = Mover(*START_R1)
        self.r2 = Mover(*START_R2)
        self.state = ms.IDLE
        self.running = False
        self.paused_state = None
        self.trail = [START_R1]
        self.found = []                 # 발견된 요구조자 위치 (발견 순)
        self.search_idx = 0             # 다음에 갈 탐색 지점 번호
        self.r1_task = 'idle'   # idle/moving/scanning/holding/search_done/returning/home
        self.r2_task = 'idle'   # idle/moving/delivering/delivered/return_wait/returning/home
        self.r1_timer = 0.0
        self.r2_timer = 0.0
        self.state_timer = 0.0
        self.r2_outbound = []
        self.elapsed = 0.0
        self.manual_goal = None         # (x, y, yaw): 수동 목표로 이동 중

    def start(self):
        """(성공 여부, 메시지)."""
        if self.running:
            return False, '이미 진행 중입니다'
        if self.paused_state is not None:
            self.state = self.paused_state
            self.paused_state = None
            self.running = True
            return True, f'시나리오 재개 ({self.state})'
        self.reset()
        self.running = True
        self._r1_next_search()
        self._set_state(ms.DISPATCH_R1)
        return True, '시나리오 시작'

    def stop(self):
        """그 자리에서 멈춘다. 다시 start 하면 이어서 진행한다."""
        if self.manual_goal is not None:
            self.manual_goal = None
            self.r1.set_route([])
            self.r1.v = 0.0
            return True, '수동 이동을 멈췄습니다'
        if not self.running:
            return True, '이미 정지 상태입니다'
        self.running = False
        self.paused_state = self.state
        self.state = ms.IDLE
        self.r1.v = 0.0
        self.r2.v = 0.0
        return True, '정지했습니다 (출동 시 이어서 진행)'

    def set_goal(self, x, y, yaw):
        """1호기 수동 목표 (직선 이동, 벽 무시). (성공 여부, 메시지)."""
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return False, '목표 값이 올바르지 않습니다'
        note = ''
        if self.running or self.paused_state is not None:
            note = ' (진행 중이던 시나리오 중단)'
            self.running = False
            self.paused_state = None
            self.state = ms.IDLE
            self.r1_task = 'idle'
            self.r2.set_route([])
            self.r2_task = 'idle'
        self.r2.v = 0.0
        self.r1.set_route([(float(x), float(y))])
        self.manual_goal = (float(x), float(y), float(yaw))
        return True, f'목표 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)로 직선 이동{note}'

    def step(self, dt):
        if not self.running:
            self.r2.v = 0.0
            if self.manual_goal is not None:
                self._step_manual(dt)
            else:
                self.r1.v = 0.0
            return
        self.elapsed += dt
        self._step_r1(dt)
        self._step_r2(dt)
        self._step_mission(dt)

    # ------------------------------------------------------------------
    # 내부
    # ------------------------------------------------------------------
    def _set_state(self, state):
        self.state = state
        self.state_timer = 0.0

    def _r1_next_search(self):
        if self.search_idx < len(SEARCH_POINTS):
            idx = self.search_idx
            self.r1.set_route(list(VIA_POINTS[idx]) + [SEARCH_POINTS[idx]])
            self.r1_task = 'moving'
        else:
            self.r1_task = 'search_done'

    def _step_manual(self, dt):
        self.r1.step(dt, self.speed)
        self._record_trail()
        if self.r1.moving:
            return
        self.r1.v = 0.0
        goal_yaw = self.manual_goal[2]
        diff = math.atan2(math.sin(goal_yaw - self.r1.yaw), math.cos(goal_yaw - self.r1.yaw))
        turn = TURN_RATE * dt
        if abs(diff) <= turn:
            self.r1.yaw = goal_yaw
            self.manual_goal = None
        else:
            self.r1.yaw += math.copysign(turn, diff)

    def _record_trail(self):
        if _dist(self.trail[-1], self.r1.position) >= TRAIL_SPACING:
            self.trail.append(self.r1.position)

    def _detect_victims(self):
        new = []
        for v in VICTIM_POSITIONS:
            if v not in self.found and _dist(v, self.r1.position) <= DETECT_RANGE:
                new.append(v)
        return new

    def _step_r1(self, dt):
        self.r1.step(dt, self.speed)
        self._record_trail()
        task = self.r1_task
        if task == 'moving' and not self.r1.moving:
            self.r1_task = 'scanning'
            self.r1_timer = 0.0
        elif task == 'scanning':
            self.r1_timer += dt
            if self.r1_timer >= SCAN_TIME:
                self.search_idx += 1
                new = self._detect_victims()
                if new:
                    self.found.extend(new)
                    self.r1_task = 'holding'
                else:
                    self._r1_next_search()
        elif task == 'returning' and not self.r1.moving:
            self.r1_task = 'home'

    def _step_r2(self, dt):
        self.r2.step(dt, self.speed)
        task = self.r2_task
        if task == 'moving' and not self.r2.moving:
            self.r2_task = 'delivering'
            self.r2_timer = 0.0
        elif task == 'delivering':
            self.r2_timer += dt
            if self.r2_timer >= DELIVER_TIME:
                self.r2_task = 'delivered'
        elif task == 'return_wait':
            self.r2_timer += dt
            if self.r2_timer >= R2_RETURN_DELAY:
                back = list(reversed(self.r2_outbound[:-1])) + [START_R2]
                self.r2.set_route(back)
                self.r2_task = 'returning'
        elif task == 'returning' and not self.r2.moving:
            self.r2_task = 'home'

    def _dispatch_r2(self):
        victim = self.found[-1]
        path = remove_loops(self.trail)
        # 요구조자 옆 정지점: trail 끝에서 요구조자 쪽으로 다가가 STANDOFF 만큼 떨어진 곳
        end = path[-1]
        d = _dist(end, victim)
        if d > VICTIM_STANDOFF:
            k = VICTIM_STANDOFF / d
            beside = (victim[0] + (end[0] - victim[0]) * k,
                      victim[1] + (end[1] - victim[1]) * k)
            path.append(beside)
        self.r2_outbound = [START_R2] + path
        self.r2.set_route(path)
        self.r2_task = 'moving'

    def _begin_return(self):
        self.r1.set_route(list(RETURN_VIA) + [START_R1])
        self.r1_task = 'returning'
        if self.r2_task == 'delivered':
            self.r2_task = 'return_wait'
            self.r2_timer = 0.0
        self._set_state(ms.RETURNING)

    def _step_mission(self, dt):
        self.state_timer += dt
        s = self.state

        if self.r1_task == 'holding':
            if s in (ms.DISPATCH_R1, ms.SEARCHING):
                self._set_state(ms.VICTIM_FOUND)
                return
            if s != ms.VICTIM_FOUND:
                # 2호기가 이미 바쁘면 1호기는 탐색을 계속한다
                self._r1_next_search()

        if s == ms.DISPATCH_R1 and self.r1_task != 'moving':
            self._set_state(ms.SEARCHING)
        elif s == ms.VICTIM_FOUND and self.state_timer >= VICTIM_HOLD_TIME:
            self._dispatch_r2()
            self._r1_next_search()
            self._set_state(ms.DISPATCH_R2)
        elif s == ms.DISPATCH_R2 and self.r2_task == 'delivering':
            self._set_state(ms.DELIVERING)
        elif s == ms.DELIVERING and self.r2_task == 'delivered':
            if self.r1_task == 'search_done':
                self._begin_return()
            else:
                self._set_state(ms.SEARCHING)
        elif (s == ms.SEARCHING and self.r1_task == 'search_done'
              and self.r2_task in ('idle', 'delivered')):
            self._begin_return()
        elif (s == ms.RETURNING and self.r1_task == 'home'
              and self.r2_task in ('idle', 'home')):
            self._set_state(ms.DONE)
            self.running = False
            self.r1.v = 0.0
            self.r2.v = 0.0
