"""실행 메뉴에서 호출하는 명령줄 입구. 핵심 알고리즘은 표준 라이브러리만 쓴다."""

import argparse
from pathlib import Path
from .experiment import benchmark, execute, make_viewer, write_csv, write_json
from .model import Grid, Robot, make_map
from .planners import ALGORITHMS, LABELS


def main():
    parser = argparse.ArgumentParser(description="구역 분할과 회전 비용을 고려한 로봇청소기 경로 비교")
    subs = parser.add_subparsers(dest="command", required=True)
    for name, help_text in (("demo", "가구 방에서 네 전략 비교"),
                            ("benchmark", "전체 실험과 비교 보고서 생성"),
                            ("run", "사용자 지도에서 한 전략 실행")):
        p = subs.add_parser(name, help=help_text)
        p.add_argument("--output", type=Path, default=Path("results") / name)
        p.add_argument("--resolution", type=float, default=.15, help="격자 간격 m")
        p.add_argument("--radius", type=float, default=.18, help="원형 몸체 반경 m")
        p.add_argument("--brush-radius", type=float, default=.18, help="청소 원판 반경 m")
        p.add_argument("--speed", type=float, default=.25, help="이동 속도 m/s")
        p.add_argument("--turn-seconds", type=float, default=1, help="90도 회전 시간 s")
        p.add_argument("--no-plots", action="store_true", help="Matplotlib 그림 생략")
        if name == "benchmark":
            p.add_argument("--repeats", type=int, default=3)
            p.add_argument("--quick", action="store_true", help="구조별 변형 0만 실험")
        elif name == "run":
            p.add_argument("--map", type=Path, required=True)
            p.add_argument("--algorithm", choices=ALGORITHMS, default="decomposed_auto")
            p.add_argument("--planning-turn", type=float, help="계획에만 적용할 회전 가중치. 평가는 공통 물리값 사용")
    args = parser.parse_args()
    try:
        robot = Robot(args.resolution, args.radius, args.brush_radius, args.speed, args.turn_seconds)
        if args.command == "benchmark":
            records, _ = benchmark(args.output, robot, args.repeats, args.quick, not args.no_plots)
            print(f"전체 {len(records)}회 실행. 결과: {args.output.resolve()}")
        else:
            grid = Grid.read(args.map) if args.command == "run" else make_map("furnished")
            strategies = [args.algorithm] if args.command == "run" else ALGORITHMS
            results = []
            for algorithm in strategies:
                world, data = execute(grid, robot, algorithm, getattr(args, "planning_turn", None))
                args.output.mkdir(parents=True, exist_ok=True)
                write_json(args.output / f"{algorithm}.json", data)
                write_csv(args.output / f"{algorithm}_trace.csv", data["trace"])
                results.append(data)
                m = data["metrics"]
                print(f"{LABELS[algorithm]}: 청소율 {m['coverage']:.0%}, {m['distance_m']:.2f}m, "
                      f"회전 {m['quarter_turns']}단위, 예상 {m['estimated_seconds']:.2f}초")
            make_viewer(args.output, {grid.name: results})
            if not args.no_plots:
                from .visuals import plot_routes
                plot_routes(world, results, args.output / "routes.png")
            print(f"경로 재생 화면: {(args.output / 'viewer.html').resolve()}")
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
