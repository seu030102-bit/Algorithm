"""재현 가능한 실험, 원자료, 요약표, 경로 재생 화면을 함께 생성한다."""

import csv
import hashlib
import json
import platform
import statistics
import sys
from dataclasses import asdict
from datetime import datetime, timedelta, timezone
from pathlib import Path
from time import perf_counter

from .model import Grid, Robot, World, make_map
from .planners import ALGORITHMS, LABELS, measure, plan_route

KINDS = ("rectangle", "l_shape", "furnished", "multi_room")
MAP_LABELS = {"rectangle": "직사각형 방", "l_shape": "ㄱ자 방", "furnished": "가구가 있는 방",
              "multi_room": "여러 방과 좁은 문"}


def write_json(path: Path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def write_csv(path: Path, rows: list[dict]):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        raise ValueError("빈 표를 저장할 수 없습니다.")
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def execute(grid: Grid, robot: Robot, algorithm: str, planning_turn: float | None = None):
    """시간에는 물리 지도 전처리, 분할, 모든 후보 탐색을 포함한다.

    경로 평가, 파일 저장, 그래프, 재생 화면 생성은 측정에서 제외한다.
    계획 시간과 가상 로봇의 작업 시간은 서로 다른 지표다.
    """
    started = perf_counter()
    world = World(grid, robot)
    prepared = perf_counter()
    plan = plan_route(world, algorithm, planning_turn)
    planned = perf_counter()
    metrics, trace = measure(world, plan)
    metrics.update({"preprocess_ms": (prepared - started) * 1000,
                    "planning_ms": (planned - prepared) * 1000,
                    "computation_ms": (planned - started) * 1000})
    data = {"schema_version": 2, "map": grid.name, "algorithm": algorithm,
            "robot": asdict(robot), "planning_turn_seconds": robot.turn_seconds if planning_turn is None else planning_turn,
            "rows": grid.rows, "start": grid.start, "target": sorted(world.target),
            "nodes": sorted(world.nodes), "path": plan.path, "phases": plan.phases,
            "cells": plan.cells, "cell_adjacency": plan.cell_adjacency,
            "decomposition_events": plan.decomposition_events,
            "chosen_axes": plan.chosen_axes, "metrics": metrics, "trace": trace}
    return world, data


def summarize(rows: list[dict]) -> list[dict]:
    groups = {}
    for row in rows:
        key = row["experiment"], row["map"], row["algorithm"], row["planning_turn_seconds"]
        groups.setdefault(key, []).append(row)
    result = []
    for (experiment, map_name, algorithm, planning_turn), values in groups.items():
        # 결정적 알고리즘을 반복해도 경로 품질은 같아야 한다. 반복은 계산 시간용이다.
        for key in ("distance_m", "quarter_turns", "estimated_seconds", "coverage",
                    "repair_moves", "overlap_ratio"):
            if len({v[key] for v in values}) != 1:
                raise RuntimeError(f"결정적 결과가 반복마다 다릅니다: {map_name}/{algorithm}/{key}")
        result.append({"experiment": experiment, "map": map_name, "algorithm": algorithm,
                       "planning_turn_seconds": planning_turn, "repeats": len(values),
                       **{key: values[0][key] for key in (
                           "cleanable_area_m2", "unserviceable_area_m2", "coverage", "primary_coverage",
                           "distance_m", "turn_events", "quarter_turns", "estimated_seconds",
                           "overlap_ratio", "overlap_area_m2", "repair_moves", "return_moves", "cell_count")},
                       "median_computation_ms": statistics.median(v["computation_ms"] for v in values)})
    return result


def generate_report(output: Path, summary: list[dict], repeats: int, robot: Robot):
    main = [r for r in summary if r["experiment"] == "main"]
    wins = {a: 0 for a in ALGORITHMS}
    for name in dict.fromkeys(r["map"] for r in main):
        choices = [r for r in main if r["map"] == name]
        best = min(r["estimated_seconds"] for r in choices)
        for r in choices:
            if abs(r["estimated_seconds"] - best) < 1e-7:
                wins[r["algorithm"]] += 1
    lines = ["# 구역 분할과 회전 비용을 고려한 로봇청소기 실험 결과", "",
             "청소 대상 면적은 시작점 연결 성분에서 원형 브러시로 덮을 수 있는 바닥 격자 중심의 집합입니다. "
             "면적은 표본 수에 격자 한 칸 면적을 곱한 근사값입니다. 몸체가 진입하지 못하는 공간은 별도로 집계합니다.", "",
             f"총 {len(main)}개 지도·전략 조합을 각각 {repeats}회 반복했습니다. "
             "경로 품질은 결정적이며 계산 시간만 중앙값으로 요약합니다. 모든 결과에 보충 청소와 최종 도크 복귀를 포함합니다.", "",
             "## 지도별 실제 결과", "",
             "| 지도 | 전략 | 청소율 | 거리 m | 90도 회전 단위 | 예상 시간 s | 재청소 면적 비율 | 보충 이동 | 계산 ms |",
             "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in main:
        lines.append(f"| {r['map']} | {LABELS[r['algorithm']]} | {r['coverage']:.0%} | {r['distance_m']:.2f} | "
                     f"{r['quarter_turns']} | {r['estimated_seconds']:.2f} | {r['overlap_ratio']:.1%} | "
                     f"{r['repair_moves']} | {r['median_computation_ms']:.3f} |")
    lines += ["", "## 이 지도 집합에서의 비교", "",
              "예상 작업 시간이 가장 짧은 지도 수입니다. 동률은 각 방법에 함께 집계하며 범용적인 우승 확률을 뜻하지 않습니다.", ""]
    for a, n in wins.items():
        lines.append(f"- {LABELS[a]}: {n}개 지도")
    lines += ["", "같은 전략의 전체 왕복과 구역 분할 왕복은 가로 방향·고정 순서를 사용합니다. "
              "방향 선택 확장은 구역마다 가로/세로, 띠 순서, 첫 진행 방향의 8개 후보를 연결 비용으로 비교합니다. "
              "따라서 분할 자체의 효과와 방향 선택의 효과는 각각 나누어 해석해야 합니다.", "",
              "## 회전 비용을 무시한 계획과의 비교", "",
              "계획할 때 회전 가중치를 0으로 둔 경로도 실제 평가는 기본 회전 시간으로 수행합니다. "
              "같은 구역 분할과 후보 집합을 사용하므로 목적함수 변경의 영향을 비교할 수 있습니다.", "",
              "| 지도 | 계획 회전 가중치 s | 거리 m | 90도 회전 단위 | 공통 조건 예상 시간 s |",
              "|---|---:|---:|---:|---:|"]
    for r in summary:
        if r["experiment"] == "turn_ablation":
            baseline = next(v for v in main if v["map"] == r["map"] and v["algorithm"] == r["algorithm"])
            for v in (r, baseline):
                lines.append(f"| {v['map']} | {v['planning_turn_seconds']:.1f} | {v['distance_m']:.2f} | "
                             f"{v['quarter_turns']} | {v['estimated_seconds']:.2f} |")
    lines += ["", "## 시간과 면적을 읽는 방법", "",
              f"예상 작업 시간 = 거리 / {robot.speed:g}m/s + 90도 회전 단위 수 × {robot.turn_seconds:g}초입니다. "
              "180도 방향 전환은 2단위입니다. 최초 방향은 자유이며 최초 회전은 부과하지 않습니다. "
              "이 수치는 실측 제품 속도나 실제 배터리 소비량이 아닙니다.", "",
              "재청소 면적은 브러시 아래에 계속 머무른 표본을 여러 번 세지 않고, "
              "브러시 밖으로 나갔다가 다시 덮인 표본의 면적을 한 번씩 집계합니다. "
              "primary_coverage와 repair_moves를 함께 보면 주 왕복 경로가 놓친 영역을 알 수 있습니다.", "",
              "sensitivity.csv는 저장된 동일 경로를 다른 회전 시간으로 다시 평가한 결과입니다. "
              "회전 시간을 바꾸어 경로까지 다시 계획한 실험과 구분합니다.", "",
              "## 실제 제품과의 연결 및 범위", "",
              "LG가 공개한 구역별 지그재그 청소와 로보락이 공개한 S자 청소에서 청소 동작의 아이디어를 가져왔습니다. "
              "제조사 내부 코드나 특정 제품의 알고리즘을 복제한 구현은 아닙니다. "
              "학술 Boustrophedon 분할의 개념을 격자 이동 그래프에 적용했습니다.", "",
              "정적 지도와 정확한 위치를 가정합니다. 외곽 따라가기 제어, SLAM, 동적 장애물, 충전 중단·재개, "
              "회전 반경이 있는 비원형 차체, 가속·감속, 먼지 흡입 물리는 구현 범위 밖입니다. "
              "도크 복귀는 시작점으로 이동하는 단계이며 적외선 정밀 도킹은 모델링하지 않습니다.", "",
              "출처와 설계 근거는 ../../docs/REFERENCES.md, 초보 설명은 ../../docs/BEGINNER_REPORT.md를 참고하세요.", ""]
    (output / "REPORT.md").write_text("\n".join(lines), encoding="utf-8")


def make_viewer(output: Path, representatives: dict[str, list[dict]]):
    template = (Path(__file__).parent / "viewer_template.html").read_text(encoding="utf-8")
    maps = []
    for name, data in representatives.items():
        first = data[0]
        kind, _, variant = name.rpartition("_")
        display_name = MAP_LABELS.get(kind, name)
        if kind in MAP_LABELS:
            display_name += " · 기본" if variant == "0" else f" · 확장 {variant}"
        maps.append({"name": name, "title": display_name, "rows": first["rows"], "robot": first["robot"],
                     "start": first["start"], "target": first["target"], "nodes": first["nodes"],
                     "runs": [{"algorithm": d["algorithm"], "label": LABELS[d["algorithm"]],
                               "path": d["path"], "phases": d["phases"], "metrics": d["metrics"],
                               "cells": d["cells"],
                               "trace": [[t["estimated_seconds"], t["coverage"]] for t in d["trace"]]}
                              for d in data]})
    payload = json.dumps(maps, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    placeholder = '<script id="experiment-data" type="application/json">[]</script>'
    if template.count(placeholder) != 1:
        raise ValueError("재생 화면의 데이터 입력 자리를 찾지 못했습니다.")
    rendered = template.replace(placeholder,
                                '<script id="experiment-data" type="application/json">' + payload + '</script>')
    (output / "viewer.html").write_text(rendered, encoding="utf-8")


def benchmark(output: Path, robot: Robot, repeats: int = 3, quick: bool = False, plots: bool = True):
    if repeats < 1:
        raise ValueError("반복 횟수는 1 이상이어야 합니다.")
    output.mkdir(parents=True, exist_ok=True)
    records, representatives, hashes = [], {}, {}
    variants = (0,) if quick else (0, 1, 2)
    for kind in KINDS:
        for variant in variants:
            grid = make_map(kind, variant)
            text = "\n".join(grid.rows) + "\n"
            (output / "maps").mkdir(exist_ok=True)
            (output / "maps" / f"{grid.name}.txt").write_text(text, encoding="utf-8")
            hashes[grid.name] = hashlib.sha256(text.encode()).hexdigest()
            representatives[grid.name] = []
            trials = [("main", a, robot.turn_seconds) for a in ALGORITHMS]
            if variant == 0:
                trials.append(("turn_ablation", "decomposed_auto", 0.0))
            for experiment, algorithm, turn in trials:
                canonical_path = None
                for repeat in range(repeats):
                    world, data = execute(grid, robot, algorithm, turn)
                    if canonical_path is None:
                        canonical_path = data["path"]
                    elif canonical_path != data["path"]:
                        raise RuntimeError("반복 실행 경로가 달라졌습니다.")
                    key = f"{experiment}_{algorithm}_{repeat}"
                    row = {"experiment": experiment, "map": grid.name, "algorithm": algorithm,
                           "planning_turn_seconds": turn, "repeat": repeat, **data["metrics"]}
                    records.append(row)
                    write_json(output / "routes" / grid.name / f"{key}.json", data)
                    if repeat == 0:
                        write_csv(output / "traces" / grid.name / f"{experiment}_{algorithm}.csv", data["trace"])
                        if experiment == "main":
                            representatives[grid.name].append(data)
                print(f"완료: {grid.name} / {LABELS[algorithm]} / {experiment}", flush=True)
    summary = summarize(records)
    write_csv(output / "runs.csv", records)
    write_csv(output / "summary.csv", summary)
    sensitivity = []
    for name, data in representatives.items():
        for d in data:
            for turn in (0, .5, 1, 2):
                m = d["metrics"]
                sensitivity.append({"map": name, "algorithm": d["algorithm"],
                                    "evaluation_turn_seconds": turn,
                                    "distance_m": m["distance_m"], "quarter_turns": m["quarter_turns"],
                                    "estimated_seconds": m["distance_m"] / robot.speed + m["quarter_turns"] * turn})
    write_csv(output / "sensitivity.csv", sensitivity)
    write_json(output / "environment.json", {
        "generated_at": datetime.now(timezone(timedelta(hours=9))).isoformat(), "python": sys.version,
        "platform": platform.platform(), "processor": platform.processor(), "robot": asdict(robot),
        "repeats": repeats, "quick": quick, "run_count": len(records), "summary_count": len(summary),
        "map_sha256": hashes, "tie_order": "up,right,down,left",
        "timing_includes": "World geometry/reachability/footprints + decomposition + all planning candidates + repair + return",
        "timing_excludes": "path evaluation, exports, plots, viewer generation",
        "initial_heading": "free; no initial turn charge", "final_condition": "clean all target samples and return to start",
        "area_model": "free tile centers covered by disks from start-connected collision-free center graph"})
    generate_report(output, summary, repeats, robot)
    make_viewer(output, representatives)
    if plots:
        from .visuals import plot_routes, plot_summary
        plot_summary(summary, output / "comparison.png")
        for name, data in representatives.items():
            if name.endswith("_0"):
                world = World(Grid.parse("\n".join(data[0]["rows"]), name), robot)
                plot_routes(world, data, output / f"{name}_routes.png")
    return records, summary
