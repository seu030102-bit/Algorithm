"""저장된 JSON을 원본으로 청소율·거리·회전·단계·CSV 요약을 다시 검사한다.

계획기의 footprint 갱신과 measure 함수를 호출하지 않고 면적을 다시 센다.
충돌 여부는 단위 테스트로 검증한 물리 조건 함수에 저장된 모든 간선을 대조한다.
사용법: 프로젝트 폴더에서 python tools/audit_results.py [결과 폴더]
"""

import csv
import hashlib
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vacuum.model import Grid, Robot, disk_segment_safe


def audit(output: Path):
    environment = json.loads((output / "environment.json").read_text(encoding="utf-8"))
    with (output / "runs.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    files = sorted((output / "routes").glob("*/*.json"))
    assert len(rows) == len(files) == environment["run_count"], "원자료 수가 다릅니다."
    index = {(r["experiment"], r["map"], r["algorithm"], int(r["repeat"])): r for r in rows}
    groups = defaultdict(list)
    for path in files:
        data = json.loads(path.read_text(encoding="utf-8"))
        name = path.stem
        experiment = "turn_ablation" if name.startswith("turn_ablation_") else "main"
        repeat = int(name.rsplit("_", 1)[1])
        row = index[(experiment, data["map"], data["algorithm"], repeat)]
        grid = Grid.parse("\n".join(data["rows"]), data["map"])
        robot = Robot(**data["robot"])
        points = [tuple(p) for p in data["path"]]
        target, nodes = set(map(tuple, data["target"])), set(map(tuple, data["nodes"]))
        assert points[0] == points[-1] == grid.start, path
        assert len(data["phases"]) == len(points), path
        assert len(data["trace"]) == len(points), path
        assert set(points) <= nodes, path
        assert len(nodes) == len(data["nodes"]), path
        cleaned, previous_brush, visits = set(), set(), defaultdict(int)
        direction, turns, turn_events = None, 0, 0
        radius = robot.brush_radius / robot.resolution
        span = math.ceil(radius)
        offsets = [(dr, dc) for dr in range(-span, span + 1) for dc in range(-span, span + 1)
                   if dr * dr + dc * dc <= radius * radius + 1e-10]
        complete_time = None
        primary_cleaned = set()
        for i, (r, c) in enumerate(points):
            assert disk_segment_safe(grid, robot, (r, c), (r, c)), path
            if i:
                a = points[i - 1]
                delta = r - a[0], c - a[1]
                assert delta in ((-1, 0), (0, 1), (1, 0), (0, -1)), path
                assert disk_segment_safe(grid, robot, a, (r, c)), path
                new_dir = ((-1, 0), (0, 1), (1, 0), (0, -1)).index(delta)
                q = 0 if direction is None else min(abs(new_dir - direction), 4 - abs(new_dir - direction))
                turns += q
                turn_events += int(q > 0)
                direction = new_dir
            brush = {(r + dr, c + dc) for dr, dc in offsets if grid.free((r + dr, c + dc))}
            for p in brush - previous_brush:
                visits[p] += 1
            previous_brush = brush
            cleaned.update(brush)
            if data["phases"][i] in ("start", "primary"):
                primary_cleaned.update(brush)
            duration = i * robot.resolution / robot.speed + turns * robot.turn_seconds
            trace = data["trace"][i]
            assert (trace["row"], trace["col"], trace["step"]) == (r, c, i), path
            assert trace["phase"] == data["phases"][i], path
            assert math.isclose(trace["coverage"], len(cleaned) / len(target)), path
            assert math.isclose(trace["estimated_seconds"], duration, abs_tol=1e-7), path
            if complete_time is None and cleaned == target:
                complete_time = duration
        # 청소율의 분모도 모든 도달 가능 중심에서 독립적으로 다시 구성한다.
        rebuilt_target = {(r + dr, c + dc) for r, c in nodes for dr, dc in offsets
                          if grid.free((r + dr, c + dc))}
        assert rebuilt_target == target == cleaned, path
        free_count = sum(ch != "#" for row_text in grid.rows for ch in row_text)
        area = robot.resolution ** 2
        checks = {"coverage": 1, "distance_m": (len(points) - 1) * robot.resolution,
                  "quarter_turns": turns, "turn_events": turn_events,
                  "estimated_seconds": duration, "completion_seconds": complete_time,
                  "primary_coverage": len(primary_cleaned) / len(target),
                  "cleanable_area_m2": len(target) * area,
                  "total_free_area_m2": free_count * area,
                  "unserviceable_area_m2": (free_count - len(target)) * area,
                  "overlap_area_m2": sum(v > 1 for v in visits.values()) * area,
                  "overlap_ratio": sum(v > 1 for v in visits.values()) / len(target),
                  "repair_moves": data["phases"].count("repair"),
                  "return_moves": data["phases"].count("return"),
                  "primary_moves": data["phases"].count("primary")}
        for key, value in checks.items():
            assert math.isclose(data["metrics"][key], value, abs_tol=1e-7), (path, key)
            assert math.isclose(float(row[key]), value, abs_tol=1e-7), (path, key, "CSV")
        assert row["docked"] == "True", path
        group = experiment, data["map"], data["algorithm"], float(data["planning_turn_seconds"])
        groups[group].append(row)
        # 구역이 있으면 이동 중심 집합을 중복 없이 정확히 분할하는지 확인한다.
        if data["cells"]:
            flattened = [tuple(p) for cell in data["cells"] for p in cell]
            assert len(flattened) == len(set(flattened)) == len(nodes), path
            assert set(flattened) == nodes, path
    with (output / "summary.csv").open(encoding="utf-8-sig", newline="") as f:
        summary = list(csv.DictReader(f))
    assert len(summary) == len(groups) == environment["summary_count"]
    for r in summary:
        key = r["experiment"], r["map"], r["algorithm"], float(r["planning_turn_seconds"])
        values = groups[key]
        assert len(values) == int(r["repeats"])
        assert math.isclose(float(r["median_computation_ms"]),
                            statistics.median(float(v["computation_ms"]) for v in values))
        for field in ("distance_m", "quarter_turns", "estimated_seconds", "coverage", "primary_coverage",
                      "overlap_ratio", "repair_moves", "return_moves", "cell_count"):
            assert all(math.isclose(float(v[field]), float(r[field])) for v in values), (key, field)
    for name, expected in environment["map_sha256"].items():
        # Windows의 줄바꿈에 의존하지 않도록 원래의 LF 표현으로 읽어 검사한다.
        text = (output / "maps" / f"{name}.txt").read_text(encoding="utf-8")
        assert hashlib.sha256(text.encode()).hexdigest() == expected, name
    html = (output / "viewer.html").read_text(encoding="utf-8")
    payload = html.split('<script id="experiment-data" type="application/json">', 1)[1].split('</script>', 1)[0]
    viewer_maps = json.loads(payload)
    assert len(viewer_maps) == len(environment["map_sha256"])
    assert all(len(m["runs"]) == 4 for m in viewer_maps)
    print(f"검증 통과: 경로 {len(files)}개, 요약 {len(summary)}개, 지도 {len(viewer_maps)}개, 재생 화면 데이터")
    return {"routes": len(files), "summary": len(summary), "maps": len(viewer_maps), "passed": True}


if __name__ == "__main__":
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("results/benchmark")
    audit(folder)
