"""위치와 진행 방향을 함께 탐색하는 회전 비용 A*.

보통의 (행,열) 탐색은 같은 위치에 도착한 뒤 어느 방향을 바라보는지
잊어버린다. 여기서는 상태를 (행,열,방향)으로 두어 다음 회전까지 비용에
정확히 반영한다. 첫 이동 전 방향은 없음(-1)이며 최초 회전은 부과하지 않는다.
"""

from heapq import heappop, heappush
from itertools import count
from math import isfinite
from .model import DIRS, Point, World


def direction(a: Point, b: Point) -> int:
    return DIRS.index((b[0] - a[0], b[1] - a[1]))


def quarter_turns(before: int, after: int) -> int:
    if before == -1:
        return 0
    diff = abs(before - after)
    return min(diff, 4 - diff)


def route_cost(world: World, path: list[Point], heading: int = -1,
               turn_seconds: float | None = None) -> tuple[float, int]:
    """이동 거리와 90도 회전 단위 수로 같은 모델의 소요 시간을 계산한다."""
    turn_cost = world.robot.turn_seconds if turn_seconds is None else turn_seconds
    cost = 0.0
    for a, b in zip(path, path[1:]):
        new_heading = direction(a, b)
        cost += world.robot.resolution / world.robot.speed
        cost += quarter_turns(heading, new_heading) * turn_cost
        heading = new_heading
    return cost, heading


def astar(world: World, start: Point, goal: Point, heading: int = -1,
          turn_seconds: float | None = None, allowed: frozenset[Point] | None = None):
    """반환값은 (실제 한 칸 경로, 계산 비용, 마지막 방향, 확장 상태 수).

    휴리스틱은 맨해튼 거리 / 속도이다. 회전 비용을 0으로 낙관하므로
    허용적이고 일관적이다. 목표 방향은 고정하지 않는다. 제한 영역 안에서
    최적 연결 경로를 구할 뿐 전체 청소 경로의 최적성을 뜻하지 않는다.
    """
    if start not in world.nodes or goal not in world.nodes:
        raise ValueError("A*의 시작점과 목표점은 이동 가능한 위치여야 합니다.")
    if allowed is not None and (start not in allowed or goal not in allowed):
        raise ValueError("제한 영역 밖의 시작점 또는 목표점입니다.")
    step = world.robot.resolution / world.robot.speed
    turn_cost = world.robot.turn_seconds if turn_seconds is None else turn_seconds
    if not isfinite(turn_cost) or turn_cost < 0:
        raise ValueError("회전 비용은 유한한 0 이상의 숫자여야 합니다.")

    def estimate(p):
        return (abs(p[0] - goal[0]) + abs(p[1] - goal[1])) * step

    initial = (start, heading)
    best, parent = {initial: 0.0}, {}
    serial = count()
    heap = [(estimate(start), 0.0, next(serial), initial)]
    expanded = 0
    while heap:
        _, cost, _, state = heappop(heap)
        if cost > best[state] + 1e-10:
            continue
        p, facing = state
        expanded += 1
        if p == goal:
            states = [state]
            while states[-1] != initial:
                states.append(parent[states[-1]])
            return [s[0] for s in reversed(states)], cost, facing, expanded
        for nxt in world.adj[p]:
            if allowed is not None and nxt not in allowed:
                continue
            new_heading = direction(p, nxt)
            new_cost = cost + step + quarter_turns(facing, new_heading) * turn_cost
            successor = (nxt, new_heading)
            if new_cost + 1e-10 < best.get(successor, float("inf")):
                best[successor], parent[successor] = new_cost, state
                heappush(heap, (new_cost + estimate(nxt), new_cost, next(serial), successor))
    raise ValueError("제한 영역 안에 연결 경로가 없습니다.")
