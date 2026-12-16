"""ARES 임무 상태 상수.

mission_fsm 과 관제 웹(frontend/src/config/missionStates.ts)이 함께 쓰는 단일 정의이다.
/mission/state (std_msgs/String) 의 data 값은 아래 문자열 중 하나여야 한다.
"""

IDLE = 'IDLE'
INITIALIZING = 'INITIALIZING'   # 출동 요청 접수 → 초기화(로봇 위치 복귀 등) 중. 끝나면 DISPATCH_R1, 실패하면 ERROR
DISPATCH_R1 = 'DISPATCH_R1'
SEARCHING = 'SEARCHING'
VICTIM_FOUND = 'VICTIM_FOUND'
DISPATCH_R2 = 'DISPATCH_R2'
DELIVERING = 'DELIVERING'
RETURNING = 'RETURNING'
DONE = 'DONE'
ERROR = 'ERROR'

# 진행 순서대로 정렬한 전체 상태 목록
ALL_STATES = (
    IDLE,
    INITIALIZING,
    DISPATCH_R1,
    SEARCHING,
    VICTIM_FOUND,
    DISPATCH_R2,
    DELIVERING,
    RETURNING,
    DONE,
    ERROR,
)

# 한국어 표시 이름
STATE_LABELS = {
    IDLE: '대기',
    INITIALIZING: '출동 준비',
    DISPATCH_R1: '정찰로봇 출동',
    SEARCHING: '탐색 중',
    VICTIM_FOUND: '요구조자 발견',
    DISPATCH_R2: '보급로봇 출동',
    DELIVERING: '물자 전달 중',
    RETURNING: '복귀 중',
    DONE: '임무 완료',
    ERROR: '오류',
}

# 단계 번호 → 단계 이름
PHASE_LABELS = {
    1: '이동',
    2: '탐지',
    3: '보급로봇 지원',
    4: '마무리',
}

# 상태 → 단계 번호. IDLE / INITIALIZING / ERROR 는 어느 단계에도 속하지 않는다.
STATE_PHASES = {
    DISPATCH_R1: 1,
    SEARCHING: 1,
    VICTIM_FOUND: 2,
    DISPATCH_R2: 3,
    DELIVERING: 3,
    RETURNING: 4,
    DONE: 4,
}


def is_valid(state):
    """정의된 상태 값이면 True."""
    return state in STATE_LABELS


def label_of(state):
    """상태의 한국어 이름. 모르는 값은 그대로 돌려준다."""
    return STATE_LABELS.get(state, str(state))


def phase_of(state):
    """상태의 단계 번호(1~4). 단계가 없으면 None."""
    return STATE_PHASES.get(state)
