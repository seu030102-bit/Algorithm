"""지도, 로봇의 물리 조건, 충돌 검사와 청소 면적의 공통 정의.

모든 계획기는 이 모듈의 동일한 이동 그래프와 청소 면적을 사용한다.
지도 한 칸은 정사각형이고, 좌표 (행, 열)는 그 정사각형의 중심이다.
면적은 격자 중심 표본 수 × 한 칸 면적으로 근사한다. 따라서 연속 공간의
정밀한 면적 적분이나 실제 흡입 성능을 측정한 것으로 해석하면 안 된다.
"""

from collections import deque
from dataclasses import dataclass
from math import ceil, hypot, isfinite
from pathlib import Path

Point = tuple[int, int]
# 동률을 재현할 수 있도록 모든 탐색에서 이 순서를 공유한다.
DIRS: tuple[Point, ...] = ((-1, 0), (0, 1), (1, 0), (0, -1))


@dataclass(frozen=True)
class Robot:
    """제품 사양이 아닌 실험용 설정. 길이 m, 속도 m/s, 회전 시간 s/90도."""

    resolution: float = 0.15
    radius: float = 0.18
    brush_radius: float = 0.18
    speed: float = 0.25
    turn_seconds: float = 1.0

    def __post_init__(self):
        values = (self.resolution, self.radius, self.brush_radius, self.speed,
                  self.turn_seconds)
        if not all(isfinite(v) for v in values):
            raise ValueError("로봇 설정은 유한한 숫자여야 합니다.")
        if min(values[:4]) <= 0 or self.turn_seconds < 0:
            raise ValueError("길이와 속도는 양수, 회전 시간은 0 이상이어야 합니다.")
        if self.brush_radius > self.radius:
            raise ValueError("현재 모델의 청소 반경은 몸체 반경 이하로 설정합니다.")

    @property
    def stride(self) -> int:
        """왕복 주행 띠의 간격. 2×청소 반경을 넘지 않게 아래로 내린다."""
        return max(1, int((2 * self.brush_radius + 1e-10) / self.resolution))


@dataclass(frozen=True)
class Grid:
    name: str
    rows: tuple[str, ...]
    start: Point

    @classmethod
    def parse(cls, text: str, name: str = "custom"):
        rows = tuple(text.strip("\r\n").splitlines())
        if not rows or not rows[0] or any(len(r) != len(rows[0]) for r in rows):
            raise ValueError("지도는 폭이 일정한 직사각형이어야 합니다.")
        if any(ch not in "#.S" for row in rows for ch in row):
            raise ValueError("지도에는 #, ., S만 사용할 수 있습니다.")
        starts = [(r, c) for r, row in enumerate(rows) for c, ch in enumerate(row)
                  if ch == "S"]
        if len(starts) != 1:
            raise ValueError("시작점 S가 정확히 하나 필요합니다.")
        return cls(name, rows, starts[0])

    @classmethod
    def read(cls, path: str | Path):
        p = Path(path)
        return cls.parse(p.read_text(encoding="utf-8-sig"), p.stem)

    @property
    def height(self):
        return len(self.rows)

    @property
    def width(self):
        return len(self.rows[0])

    def free(self, p: Point) -> bool:
        r, c = p
        return (0 <= r < self.height and 0 <= c < self.width
                and self.rows[r][c] != "#")


def interval_gap(a: float, b: float, c: float, d: float) -> float:
    """닫힌 구간 [a,b], [c,d] 사이의 최소 거리. 겹치면 0."""
    return max(c - b, a - d, 0.0)


def disk_segment_safe(grid: Grid, robot: Robot, a: Point, b: Point) -> bool:
    """원형 몸체가 a에서 b로 이동할 때의 연속 충돌 검사.

    축에 평행한 선분과 장애물 사각형의 최소 거리를 직접 계산한다.
    끝점만 확인하면 회전 모서리 근처의 충돌을 놓칠 수 있으므로 선분
    전체를 검사한다. 접촉(거리=반경)은 허용하며 EPS는 반올림 오차용이다.
    """
    if a != b and abs(a[0] - b[0]) + abs(a[1] - b[1]) != 1:
        return False
    rad = robot.radius / robot.resolution
    y0, y1 = sorted((a[0], b[0]))
    x0, x1 = sorted((a[1], b[1]))
    # 지도 바깥도 장애물이다. 좌표는 각 격자의 중심 기준이다.
    if min(y0 + .5, x0 + .5, grid.height - .5 - y1,
           grid.width - .5 - x1) < rad - 1e-10:
        return False
    reach = ceil(rad + .5)
    for r in range(max(0, y0 - reach), min(grid.height, y1 + reach + 1)):
        for c in range(max(0, x0 - reach), min(grid.width, x1 + reach + 1)):
            if grid.rows[r][c] != "#":
                continue
            dy = interval_gap(y0, y1, r - .5, r + .5)
            dx = interval_gap(x0, x1, c - .5, c + .5)
            if dy * dy + dx * dx < rad * rad - 1e-10:
                return False
    return True


class World:
    """몸체가 이동할 수 있는 연결 그래프와 브러시의 면적 표본을 만든다."""

    def __init__(self, grid: Grid, robot: Robot):
        self.grid, self.robot = grid, robot
        self.safe = { (r, c) for r in range(grid.height) for c in range(grid.width)
                     if grid.free((r, c)) and disk_segment_safe(grid, robot, (r, c), (r, c)) }
        if grid.start not in self.safe:
            raise ValueError("시작점에 로봇 몸체가 들어가지 못합니다. 벽에서 더 띄워 주세요.")
        adjacency = {}
        # 간선도 같은 물리 충돌 조건을 만족해야 한다. 방향과 무관한 검사다.
        for p in sorted(self.safe):
            adjacency[p] = tuple((p[0] + dr, p[1] + dc) for dr, dc in DIRS
                                 if (p[0] + dr, p[1] + dc) in self.safe
                                 and disk_segment_safe(grid, robot, p, (p[0] + dr, p[1] + dc)))
        reachable = {grid.start}
        q = deque([grid.start])
        while q:
            for nxt in adjacency[q.popleft()]:
                if nxt not in reachable:
                    reachable.add(nxt)
                    q.append(nxt)
        self.nodes = frozenset(reachable)
        self.adj = {p: tuple(v for v in adjacency[p] if v in reachable)
                    for p in sorted(reachable)}
        ratio = robot.brush_radius / robot.resolution
        span = ceil(ratio)
        offsets = [(r, c) for r in range(-span, span + 1)
                   for c in range(-span, span + 1) if hypot(r, c) <= ratio + 1e-10]
        # footprint[p]는 p에 몸체 중심을 놓았을 때 청소하는 바닥 중심 표본이다.
        # 정수 격자의 축 방향 1칸 이동에서는 선분 캡슐의 표본 집합이 양 끝
        # 원판 표본의 합집합과 같다. 중간 구간을 생략해 면적을 누락하지 않는다.
        self.footprint = {
            p: frozenset((p[0] + dr, p[1] + dc) for dr, dc in offsets
                         if grid.free((p[0] + dr, p[1] + dc))) for p in sorted(reachable)
        }
        owners: dict[Point, list[Point]] = {}
        for p, points in self.footprint.items():
            for tile in sorted(points):
                owners.setdefault(tile, []).append(p)
        self.owners = owners
        self.target = frozenset(owners)
        self.free_tiles = frozenset((r, c) for r in range(grid.height)
                                    for c in range(grid.width) if grid.free((r, c)))

    def validate_path(self, path: list[Point]):
        """저장된 경로의 모든 한 칸 이동을 이동 그래프와 대조한다."""
        if not path or path[0] != self.grid.start:
            raise ValueError("경로는 시작점에서 시작해야 합니다.")
        if any(p not in self.nodes for p in path):
            raise ValueError("몸체가 진입할 수 없는 위치가 경로에 있습니다.")
        if any(b not in self.adj[a] for a, b in zip(path, path[1:])):
            raise ValueError("충돌하거나 한 번에 여러 칸을 이동하는 경로입니다.")


def make_map(kind: str, variant: int = 0) -> Grid:
    """고정된 네 구조의 변형 지도. 난수 없이 항상 같은 입력을 재현한다."""
    h, w = 28 + variant * 4, 38 + variant * 4
    board = [["#" if r in (0, h - 1) or c in (0, w - 1) else "."
              for c in range(w)] for r in range(h)]

    def rect(r0, r1, c0, c1):
        for r in range(r0, r1):
            for c in range(c0, c1):
                board[r][c] = "#"

    if kind == "l_shape":
        rect(1, h // 2, w // 2, w - 1)
    elif kind == "furnished":
        rect(h // 3, h // 3 + 5, w // 3, w // 3 + 7)
        for r, c in [(6, 7), (6, w - 8), (h - 7, 8), (h - 8, w - 9)]:
            rect(r, r + 2, c, c + 2)
    elif kind == "multi_room":
        mid = w // 2
        rect(1, h - 1, mid, mid + 1)
        for r in range(h // 2 - 3, h // 2 + 3):
            board[r][mid] = "."
        rect(h // 2, h // 2 + 1, mid + 1, w - 1)
        for c in range(w - 9, w - 3):
            board[h // 2][c] = "."
    elif kind != "rectangle":
        raise ValueError("알 수 없는 지도 종류입니다.")
    board[3][3] = "S"
    return Grid.parse("\n".join("".join(row) for row in board), f"{kind}_{variant}")
