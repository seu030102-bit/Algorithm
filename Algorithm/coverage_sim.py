"""Robot vacuum coverage simulator. Python 3.10+, standard library only."""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import random
import statistics
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from xml.sax.saxutils import escape


@dataclass(frozen=True)
class Grid:
    rows: tuple[str, ...]

    def __post_init__(self):
        if not self.rows or not self.rows[0] or any(len(r) != len(self.rows[0]) for r in self.rows):
            raise ValueError('Map must be a nonempty rectangle')
        if any(c not in '.#S' for r in self.rows for c in r):
            raise ValueError('Use only ., # and S')
        if sum(r.count('S') for r in self.rows) != 1:
            raise ValueError('Map must have exactly one S')

    @property
    def start(self):
        return next((r, row.index('S')) for r, row in enumerate(self.rows) if 'S' in row)

    def neighbors(self, cell):
        r, c = cell
        # Fixed tie order: right, down, left, up.
        for dr, dc in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < len(self.rows) and 0 <= nc < len(self.rows[0]) and self.rows[nr][nc] != '#':
                yield nr, nc

    def reachable(self):
        seen, queue = {self.start}, deque([self.start])
        while queue:
            for cell in self.neighbors(queue.popleft()):
                if cell not in seen:
                    seen.add(cell)
                    queue.append(cell)
        return seen


def bfs(grid, start, targets):
    """Shortest path to the first target; includes both endpoints."""
    parent, queue = {start: None}, deque([start])
    while queue:
        cell = queue.popleft()
        if cell in targets:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1]
        for nxt in grid.neighbors(cell):
            if nxt not in parent:
                parent[nxt] = cell
                queue.append(nxt)
    raise ValueError('Target is unreachable')


def exhaustive(grid, cells, deadline):
    """Enumerate visit orders in shortest-path metric; optimal only if finished."""
    if len(cells) > 10:
        raise ValueError('Exhaustive search is limited to 10 reachable cells')
    paths = {}
    for a in sorted(cells):
        for b in sorted(cells):
            if time.perf_counter() >= deadline:
                return None, False
            paths[a, b] = bfs(grid, a, {b})
    others = sorted(cells - {grid.start})
    best, best_cost = None, float('inf')
    for order in itertools.permutations(others):
        if time.perf_counter() >= deadline:
            return best, False
        sequence = (grid.start,) + order
        cost = sum(len(paths[a, b]) - 1 for a, b in zip(sequence, sequence[1:]))
        if cost < best_cost:
            best_cost = cost
            best = [grid.start]
            for a, b in zip(sequence, sequence[1:]):
                best.extend(paths[a, b][1:])
    return best, True


def simulate(grid, algorithm='greedy', budget=None, seed=0, timeout=5.0):
    if algorithm not in ('random', 'greedy', 'exact', 'zigzag'):
        raise ValueError('Unknown algorithm')
    if budget is not None and budget < 0:
        raise ValueError('Budget must be nonnegative')
    if timeout < 0:
        raise ValueError('Timeout must be nonnegative')
    begin = time.perf_counter()
    cells = grid.reachable()
    cap = 10 * len(cells) if budget is None else budget
    route, visited = [grid.start], {grid.start}
    rng = random.Random(seed)
    optimal, timed_out = False, False
    if algorithm == 'exact':
        plan, finished = exhaustive(grid, cells, begin + timeout)
        timed_out = not finished
        if plan:
            for cell in plan[1:]:
                if len(route) - 1 >= cap or visited == cells:
                    break
                route.append(cell)
                visited.add(cell)
        optimal = finished and visited == cells
    else:
        # Zigzag is an optional ordered-target sweep with BFS obstacle detours.
        targets = sorted(cells, key=lambda p: (p[0], p[1] if p[0] % 2 == 0 else -p[1]))
        while visited != cells and len(route) - 1 < cap:
            if algorithm == 'random':
                segment = [rng.choice(list(grid.neighbors(route[-1])))]
            elif algorithm == 'greedy':
                segment = bfs(grid, route[-1], cells - visited)[1:]
            else:
                target = next(c for c in targets if c not in visited)
                segment = bfs(grid, route[-1], {target})[1:]
            for cell in segment:
                if len(route) - 1 >= cap:
                    break
                route.append(cell)
                visited.add(cell)
    elapsed = (time.perf_counter() - begin) * 1000
    # Trace generation and all exports are outside algorithm timing.
    seen, trace = set(), []
    for cell in route:
        seen.add(cell)
        trace.append(len(seen) / len(cells))
    complete = visited == cells
    return dict(algorithm=algorithm, seed=seed, budget=cap, reachable=len(cells),
                cleaned=len(visited), coverage=len(visited) / len(cells),
                moves=len(route) - 1, revisits=len(route) - len(visited),
                complete=complete, completion_moves=len(route) - 1 if complete else None,
                runtime_ms=elapsed, timed_out=timed_out, optimal=optimal,
                route=route, coverage_trace=trace)


def make_map(size, kind):
    rows = [['.'] * size for _ in range(size)]
    if kind == 'furnished':
        for r in range(2, size - 1, 4):
            for c in range(2, size - 1, 4):
                rows[r][c] = '#'
    elif kind == 'doorway':
        for r in range(size):
            if r != size // 2:
                rows[r][size // 2] = '#'
    elif kind != 'open':
        raise ValueError('Unknown map kind')
    rows[0][0] = 'S'
    return Grid(tuple(''.join(row) for row in rows))


def write_svg(grid, result, filename):
    unit, top = 24, 65
    width = max(640, len(grid.rows[0]) * unit)
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{len(grid.rows)*unit+top+15}">',
             '<rect width="100%" height="100%" fill="white"/>',
             f'<text x="8" y="20" font-family="sans-serif">{escape(result["algorithm"])} | coverage {result["coverage"]:.1%} | moves {result["moves"]}</text>',
             '<text x="8" y="43" font-family="sans-serif">Green: cleaned; gray: obstacle; red: start; blue: end</text>']
    visited = set(result['route'])
    for r, row in enumerate(grid.rows):
        for c, value in enumerate(row):
            color = '#555' if value == '#' else '#b6e8ba' if (r, c) in visited else '#fafafa'
            parts.append(f'<rect x="{c*unit}" y="{r*unit+top}" width="{unit}" height="{unit}" fill="{color}" stroke="#aaa"/>')
    points = ' '.join(f'{c*unit+unit/2},{r*unit+top+unit/2}' for r, c in result['route'])
    parts.append(f'<polyline points="{points}" fill="none" stroke="#2959be" stroke-opacity="0.55" stroke-width="2"/>')
    for cell, color, radius in ((grid.start, 'red', 6), (result['route'][-1], 'blue', 3)):
        r, c = cell
        parts.append(f'<circle cx="{c*unit+unit/2}" cy="{r*unit+top+unit/2}" r="{radius}" fill="{color}"/>')
    filename.write_text('\n'.join(parts) + '</svg>', encoding='utf-8')


def export_run(grid, result, folder, name):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / f'{name}.json').write_text(json.dumps(dict(map=grid.rows, **result), indent=2), encoding='utf-8')
    write_svg(grid, result, folder / f'{name}.svg')


def benchmark(folder, sizes, trials, timeout):
    if trials < 1 or any(s < 3 for s in sizes):
        raise ValueError('Trials >= 1 and sizes >= 3 required')
    folder.mkdir(parents=True, exist_ok=True)
    records = []
    def record(grid, name, algorithm, seed):
        result = simulate(grid, algorithm, seed=seed, timeout=timeout)
        records.append(dict(map=name, **{k: v for k, v in result.items() if k not in ('route', 'coverage_trace')}))
        if seed == 0:
            export_run(grid, result, folder, f'{name}_{algorithm}')
    for size in sizes:
        for kind in ('open', 'furnished', 'doorway'):
            grid, name = make_map(size, kind), f'{kind}_{size}'
            (folder / f'{name}.txt').write_text('\n'.join(grid.rows) + '\n', encoding='utf-8')
            for algorithm in ('random', 'greedy'):
                for seed in range(trials if algorithm == 'random' else 3):
                    record(grid, name, algorithm, seed)
    for n in range(4, 11):
        # Fixed two-row connected layouts, N cells; geometry is intentionally simple.
        w = (n + 1) // 2
        grid = Grid(('S' + '.' * (w - 1), '.' * (n - w) + '#' * (2 * w - n)))
        for algorithm in ('exact', 'greedy'):
            for seed in range(3):
                record(grid, f'tiny_{n}', algorithm, seed)
    with (folder / 'runs.csv').open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    summaries = []
    for name, algorithm in dict.fromkeys((r['map'], r['algorithm']) for r in records):
        group = [r for r in records if r['map'] == name and r['algorithm'] == algorithm]
        finished = [r['completion_moves'] for r in group if r['complete']]
        summaries.append(dict(map=name, algorithm=algorithm, runs=len(group),
                              mean_coverage=statistics.mean(r['coverage'] for r in group),
                              stdev_coverage=statistics.stdev(r['coverage'] for r in group) if len(group)>1 else 0,
                              completed=len(finished), timeouts=sum(r['timed_out'] for r in group),
                              mean_completion_moves=statistics.mean(finished) if finished else None,
                              median_runtime_ms=statistics.median(r['runtime_ms'] for r in group)))
    with (folder / 'summary.csv').open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(summaries[0]))
        writer.writeheader()
        writer.writerows(summaries)
    (folder / 'environment.json').write_text(json.dumps(dict(python=__import__('sys').version,
        platform=__import__('platform').platform(), sizes=sizes, trials=trials,
        exact_timeout_seconds=timeout, budget='10 * reachable', tie_order='right,down,left,up'), indent=2), encoding='utf-8')
    return summaries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--benchmark', action='store_true')
    parser.add_argument('--algorithm', choices=('random', 'greedy', 'exact', 'zigzag'), default='greedy')
    parser.add_argument('--size', type=int, default=10)
    parser.add_argument('--kind', choices=('open', 'furnished', 'doorway'), default='open')
    parser.add_argument('--map', type=Path)
    parser.add_argument('--budget', type=int)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--trials', type=int, default=10)
    parser.add_argument('--sizes', type=int, nargs='+', default=[10, 20, 40])
    parser.add_argument('--timeout', type=float, default=5)
    parser.add_argument('--output', type=Path, default=Path('results'))
    args = parser.parse_args()
    try:
        if args.timeout < 0 or args.size < 1:
            raise ValueError('Size must be positive; timeout must be nonnegative')
        if args.benchmark:
            summaries = benchmark(args.output, args.sizes, args.trials, args.timeout)
            print(f'{len(summaries)} comparison groups saved to {args.output}')
        else:
            grid = Grid(tuple(args.map.read_text(encoding='utf-8-sig').splitlines())) if args.map else make_map(args.size, args.kind)
            result = simulate(grid, args.algorithm, args.budget, args.seed, args.timeout)
            export_run(grid, result, args.output, args.algorithm)
            print(json.dumps({k:v for k,v in result.items() if k not in ('route', 'coverage_trace')}, indent=2))
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
