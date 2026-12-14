"""격자 버전의 Boustrophedon 구역 분할.

각 스캔 행의 연결 구간을 찾는다. 이전 행과 현재 행이 일대일로 연결되는
동안에는 같은 구역이다. 구간이 갈라지거나 합쳐지는 임계 행에서는 새
구역을 시작한다. 연속 다각형 논문의 개념을 이산 이동 그래프에 적용한
구현이며 원 논문의 연속 기하 완전성 정리를 그대로 주장하지 않는다.
"""

from dataclasses import dataclass
from .model import Point, World


def transform(p: Point, axis: str) -> Point:
    if axis not in ("horizontal", "vertical"):
        raise ValueError("방향은 horizontal 또는 vertical이어야 합니다.")
    return p if axis == "horizontal" else (p[1], p[0])


def runs(values):
    """정수들의 집합을 빠짐없이 덮는 최대 연속 구간 목록을 만든다."""
    result: list[list[int]] = []
    for value in sorted(values):
        if not result or value != result[-1][-1] + 1:
            result.append([value])
        else:
            result[-1].append(value)
    return result


@dataclass
class Decomposition:
    cells: list[frozenset[Point]]
    labels: dict[Point, int]
    adjacency: list[tuple[int, int]]
    events: list[dict]
    axis: str


def decompose(world: World, axis: str = "horizontal") -> Decomposition:
    scan = {}
    for p in world.nodes:
        row, col = transform(p, axis)
        scan.setdefault(row, set()).add(col)
    cells: list[set[Point]] = []
    previous: list[tuple[list[Point], int]] = []
    events = []
    for row in range(min(scan), max(scan) + 1):
        current = [[transform((row, col), axis) for col in cols]
                   for cols in runs(scan.get(row, []))]
        # 간격 겹침만으로 판단하지 않고 실제 충돌 없는 간선을 확인한다.
        incoming = [set() for _ in current]
        outgoing = [set() for _ in previous]
        lookup = {p: j for j, (points, _) in enumerate(previous) for p in points}
        for i, points in enumerate(current):
            for p in points:
                for v in world.adj[p]:
                    if v in lookup:
                        j = lookup[v]
                        incoming[i].add(j)
                        outgoing[j].add(i)
        next_previous = []
        for i, points in enumerate(current):
            parents = incoming[i]
            if len(parents) == 1 and len(outgoing[next(iter(parents))]) == 1:
                cell_id = previous[next(iter(parents))][1]
            else:
                cell_id = len(cells)
                cells.append(set())
                events.append({"scan": row, "cell": cell_id,
                               "kind": "birth" if not parents else
                               "merge" if len(parents) > 1 else "split"})
            cells[cell_id].update(points)
            next_previous.append((points, cell_id))
        previous = next_previous
    labels = {p: i for i, points in enumerate(cells) for p in points}
    adjacency = sorted({tuple(sorted((labels[p], labels[v]))) for p in world.nodes
                        for v in world.adj[p] if labels[p] != labels[v]})
    return Decomposition([frozenset(c) for c in cells], labels, adjacency, events, axis)
