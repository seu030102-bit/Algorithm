"""동일한 몸체·브러시·A* 연결기를 사용하는 세 청소 전략과 방향 실험.

nearest: 가까운 곳에서 새 면적을 청소할 수 있는 위치를 BFS로 선택한다.
sweep: 지도 전체의 같은 높이 주행 띠를 순서대로 왕복한다.
decomposed: 연결 구조가 달라지는 곳에서 분할한 구역을 하나씩 왕복한다.
decomposed_auto: 같은 구역에 대해 8가지 방향·시작 순서를 비교하는 확장이다.

왕복 주행이 놓친 가장자리 표본은 모든 전략에 공통인 보충 청소로 처리한다.
보충 이동을 결과에서 숨기지 않고 별도 기록하며, 마지막 도크 복귀도 포함한다.
"""

from collections import deque
from dataclasses import dataclass, field
from math import isfinite
from .decomposition import decompose, runs, transform
from .model import Point, World
from .search import astar, direction, quarter_turns, route_cost

ALGORITHMS = ("nearest", "sweep", "decomposed", "decomposed_auto")
LABELS = {"nearest": "가까운 미청소 위치", "sweep": "전체 왕복",
          "decomposed": "구역 분할 왕복", "decomposed_auto": "구역 분할 + 방향 선택"}


@dataclass
class Plan:
    algorithm: str
    path: list[Point]
    phases: list[str]
    cleaned: set[Point] = field(default_factory=set)
    heading: int = -1
    search_expansions: int = 0
    connector_calls: int = 0
    cells: list[list[Point]] = field(default_factory=list)
    cell_adjacency: list[tuple[int, int]] = field(default_factory=list)
    decomposition_events: list[dict] = field(default_factory=list)
    chosen_axes: list[str] = field(default_factory=list)
    primary_coverage: float = 0.0


def nearest_goal(world: World, start: Point, goals: set[Point]) -> Point:
    """장애물을 통과하지 않는 실제 간선 수가 최소인 목표. 회전은 별도다."""
    q, visited = deque([start]), {start}
    while q:
        p = q.popleft()
        if p in goals:
            return p
        for v in world.adj[p]:
            if v not in visited:
                visited.add(v)
                q.append(v)
    raise ValueError("도달할 수 있는 목표가 없습니다.")


def append_path(world: World, plan: Plan, segment: list[Point], phase: str):
    if segment[0] != plan.path[-1]:
        raise ValueError("경로 조각이 이전 위치와 연결되지 않습니다.")
    for p in segment[1:]:
        plan.heading = direction(plan.path[-1], p)
        plan.path.append(p)
        plan.phases.append(phase)
        plan.cleaned.update(world.footprint[p])


def connect(world: World, plan: Plan, goal: Point, phase: str,
            planning_turn: float, allowed: frozenset[Point] | None = None):
    path, _, _, expanded = astar(world, plan.path[-1], goal, plan.heading,
                                 planning_turn, allowed)
    plan.search_expansions += expanded
    plan.connector_calls += 1
    append_path(world, plan, path, phase)


def lane_waypoints(points: frozenset[Point], stride: int, axis: str,
                   reverse_rows: bool = False, first_reverse: bool = False):
    """주행 띠의 양 끝점을 생성한다. 구멍이 있으면 같은 행도 여러 띠다.

    고정 간격만 사용하면 마지막 벽 쪽 띠가 빠지므로 마지막 행도 포함한다.
    모든 점을 방문하도록 강제하지 않는다. 실제 청소 폭이 그 사이를 덮는다.
    """
    scan = {}
    for p in points:
        r, c = transform(p, axis)
        scan.setdefault(r, set()).add(c)
    rows = list(range(min(scan), max(scan) + 1, stride))
    if rows[-1] != max(scan):
        rows.append(max(scan))
    if reverse_rows:
        rows.reverse()
    targets = []
    for index, row in enumerate(rows):
        backwards = bool(index % 2) ^ first_reverse
        segments = runs(scan.get(row, []))
        if backwards:
            segments.reverse()
        for segment in segments:
            a, b = (segment[-1], segment[0]) if backwards else (segment[0], segment[-1])
            for col in (a, b):
                p = transform((row, col), axis)
                if not targets or targets[-1] != p:
                    targets.append(p)
    return targets


def finish_coverage(world: World, plan: Plan, planning_turn: float, phase: str):
    """분모에 포함된 미청소 표본을 실제로 덮을 수 있는 위치를 방문한다.

    미청소 표본마다 적어도 하나의 owners가 있고, 각 반복은 새 표본을
    하나 이상 청소한다. 유한 연결 그래프이므로 종료와 표본 전체 청소를
    보장한다. 그 대신 최단 경로나 최소 회전은 보장하지 않는다.
    """
    while missing := world.target - plan.cleaned:
        goals = {p for tile in sorted(missing) for p in world.owners[tile]}
        goal = nearest_goal(world, plan.path[-1], goals)
        before = len(plan.cleaned)
        connect(world, plan, goal, phase, planning_turn)
        if len(plan.cleaned) <= before:
            raise RuntimeError("보충 청소가 새 면적을 청소하지 못했습니다.")


def candidate(world: World, start: Point, heading: int, points: frozenset[Point],
              targets: list[Point], planning_turn: float):
    """한 구역의 후보를 끝까지 연결하여 해당 모델의 비용을 직접 평가한다."""
    path, cost, expanded = [start], 0.0, 0
    for target in targets:
        # 최초 진입은 전체 지도에서, 진입한 뒤에는 현재 구역 안에서 이동한다.
        allowed = points if path[-1] in points else None
        part, value, heading, n = astar(world, path[-1], target, heading,
                                        planning_turn, allowed)
        path.extend(part[1:])
        cost += value
        expanded += n
    return path, cost, heading, expanded


def plan_route(world: World, algorithm: str, planning_turn: float | None = None) -> Plan:
    if algorithm not in ALGORITHMS:
        raise ValueError("지원하지 않는 청소 전략입니다.")
    turn = world.robot.turn_seconds if planning_turn is None else planning_turn
    if not isfinite(turn) or turn < 0:
        raise ValueError("계획 회전 비용은 유한한 0 이상의 숫자여야 합니다.")
    plan = Plan(algorithm, [world.grid.start], ["start"],
                set(world.footprint[world.grid.start]))
    if algorithm == "nearest":
        finish_coverage(world, plan, turn, "primary")
    elif algorithm == "sweep":
        targets = lane_waypoints(world.nodes, world.robot.stride, "horizontal")
        for p in targets:
            connect(world, plan, p, "primary", turn)
        plan.chosen_axes = ["horizontal"]
    else:
        division = decompose(world)
        plan.cells = [sorted(cell) for cell in division.cells]
        plan.cell_adjacency = division.adjacency
        plan.decomposition_events = division.events
        remaining = set(range(len(division.cells)))
        while remaining:
            # 그래프 거리로 가까운 구역을 선택한다. 전체 구역 순서의 최적해는 아니다.
            goals = set().union(*(division.cells[i] for i in sorted(remaining)))
            entry = nearest_goal(world, plan.path[-1], goals)
            cell_id = division.labels[entry]
            points = division.cells[cell_id]
            axes = ("horizontal", "vertical") if algorithm == "decomposed_auto" else ("horizontal",)
            options = []
            for axis in axes:
                for reverse_rows in ((False, True) if algorithm == "decomposed_auto" else (False,)):
                    for first_reverse in ((False, True) if algorithm == "decomposed_auto" else (False,)):
                        targets = lane_waypoints(points, world.robot.stride, axis,
                                                 reverse_rows, first_reverse)
                        trial = candidate(world, plan.path[-1], plan.heading, points, targets, turn)
                        plan.search_expansions += trial[3]
                        plan.connector_calls += len(targets)
                        options.append((trial[1], len(options), axis, trial[0]))
            _, _, chosen_axis, path = min(options)
            append_path(world, plan, path, "primary")
            plan.chosen_axes.append(chosen_axis)
            remaining.remove(cell_id)
    plan.primary_coverage = len(plan.cleaned) / len(world.target)
    finish_coverage(world, plan, turn, "repair")
    # 시작점을 도크로 간주한다. 모든 방법에 같은 복귀 조건을 적용한다.
    connect(world, plan, world.grid.start, "return", turn)
    world.validate_path(plan.path)
    if plan.cleaned != world.target:
        raise RuntimeError("청소 대상 면적을 모두 덮지 못했습니다.")
    return plan


def measure(world: World, plan: Plan) -> tuple[dict, list[dict]]:
    """계획에서 사용한 가중치와 별개로 공통 물리 조건에서 경로를 재평가한다."""
    visited = set()
    hits: dict[Point, int] = {}
    heading, total_quarters, turns, movement = -1, 0, 0, 0.0
    first_complete = None
    trace = []
    for index, p in enumerate(plan.path):
        # 연속된 순간에 계속 브러시 아래에 있던 표본을 재청소로 세지 않는다.
        # 브러시 밖으로 나갔다가 다시 들어온 표본을 재청소한 것으로 센다.
        now = world.footprint[p]
        previous = world.footprint[plan.path[index - 1]] if index else frozenset()
        for tile in now - previous:
            hits[tile] = hits.get(tile, 0) + 1
        visited.update(now)
        if index:
            facing = direction(plan.path[index - 1], p)
            q = quarter_turns(heading, facing)
            total_quarters += q
            turns += int(q > 0)
            movement += world.robot.resolution / world.robot.speed
            heading = facing
        elapsed = movement + total_quarters * world.robot.turn_seconds
        if first_complete is None and len(visited) == len(world.target):
            first_complete = elapsed
        trace.append({"step": index, "row": p[0], "col": p[1],
                      "phase": plan.phases[index], "coverage": len(visited) / len(world.target),
                      "estimated_seconds": elapsed})
    area = world.robot.resolution ** 2
    counts = {phase: plan.phases.count(phase) for phase in ("primary", "repair", "return")}
    metrics = {
        "coverage": len(visited) / len(world.target),
        "primary_coverage": plan.primary_coverage,
        "cleanable_area_m2": len(world.target) * area,
        "total_free_area_m2": len(world.free_tiles) * area,
        "unserviceable_area_m2": len(world.free_tiles - world.target) * area,
        "distance_m": (len(plan.path) - 1) * world.robot.resolution,
        "turn_events": turns, "quarter_turns": total_quarters,
        "estimated_seconds": movement + total_quarters * world.robot.turn_seconds,
        "completion_seconds": first_complete,
        "overlap_area_m2": sum(v >= 2 for v in hits.values()) * area,
        "overlap_ratio": sum(v >= 2 for v in hits.values()) / len(world.target),
        "primary_moves": counts["primary"], "repair_moves": counts["repair"],
        "return_moves": counts["return"], "cell_count": len(plan.cells),
        "connector_calls": plan.connector_calls, "expanded_states": plan.search_expansions,
        "docked": plan.path[-1] == world.grid.start,
    }
    return metrics, trace
