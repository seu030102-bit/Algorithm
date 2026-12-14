"""SLAM 지도와 기존 청소 전략을 연결하고 정답 환경에서 독립 평가한다."""
from pathlib import Path
from .model import Grid, Robot, World, disk_segment_safe
from .experiment import execute, make_viewer, write_csv, write_json
from .planners import ALGORITHMS


def estimated_grid(odds, start):
    """관측된 빈 공간만 주행 허용. 미관측(0)과 장애물은 모두 벽으로 취급한다.

    지도 크기와 초기 도크 좌표는 알려진 설정이다. 정답 지도에서 빈 공간을
    복사하거나 도크 주위를 임의로 뚫지 않는다. 도크가 막혔다면 실패로 남긴다.
    """
    rows = [['.' if value < -0.2 else '#' for value in row] for row in odds]
    r, c = start
    if rows[r][c] != '.':
        raise ValueError('추정 지도에서 도크가 빈 공간으로 관측되지 않았습니다.')
    rows[r][c] = 'S'
    return Grid.parse('\n'.join(''.join(row) for row in rows), 'estimated')


def compare_cleaning(odds, truth_rows, start, output):
    """동일 로봇·전략으로 정답 지도와 추정 지도에서 각각 계획한다.

    추정 지도 계획기는 정답 환경에 접근하지 않는다. 계획 완료 후 평가기만
    정답 환경에서 충돌 여부와 실제 청소율을 계산한다. 실행 중 위치 오차는
    추가하지 않는 지도 품질 비교이며 폐루프 실제 주행 실험은 아니다.
    """
    folder = Path(output)
    folder.mkdir(parents=True, exist_ok=True)
    rows = [list(row.replace('S', '.')) for row in truth_rows]
    rows[start[0]][start[1]] = 'S'
    truth = Grid.parse('\n'.join(''.join(row) for row in rows), 'ground_truth')
    estimated = estimated_grid(odds, start)
    robot = Robot()
    true_world = World(truth, robot)
    records, views = [], {}
    for grid in (truth, estimated):
        views[grid.name] = []
        for algorithm in ALGORITHMS:
            try:
                _, data = execute(grid, robot, algorithm)
                path = data['path']
                # 충돌 직전까지만 실제로 이동한 것으로 평가한다. 벽을 통과한
                # 이후의 가상 청소 면적을 성능에 포함하면 안 된다.
                safe_path = [path[0]]
                collision = False
                for a, b in zip(path, path[1:]):
                    if not disk_segment_safe(truth, robot, a, b):
                        collision = True
                        break
                    safe_path.append(b)
                cleaned = set()
                for p in safe_path:
                    cleaned.update(true_world.footprint.get(p, set()))
                records.append(dict(map=grid.name, algorithm=algorithm, status='collision' if collision else 'complete',
                                    planned_coverage=data['metrics']['coverage'],
                                    true_coverage=len(cleaned & true_world.target)/len(true_world.target),
                                    safe_moves=len(safe_path)-1, planned_distance_m=data['metrics']['distance_m'],
                                    planned_seconds=data['metrics']['estimated_seconds'],
                                    actual_docked=not collision and safe_path[-1] == start))
                views[grid.name].append(data)
                write_json(folder / f'{grid.name}_{algorithm}.json', data)
            except ValueError as exc:
                records.append(dict(map=grid.name, algorithm=algorithm, status=str(exc), planned_coverage=None,
                                    true_coverage=None, safe_moves=0, planned_distance_m=None,
                                    planned_seconds=None, actual_docked=False))
    write_csv(folder / 'cleaning.csv', records)
    if any(views.values()):
        make_viewer(folder, {k:v for k,v in views.items() if v})
    return records
