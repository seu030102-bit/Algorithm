"""저장된 SLAM 결과를 독립 재계산한다. 프로젝트 폴더에서 실행한다."""
import csv
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vacuum.model import Grid, Robot, World, disk_segment_safe


def audit(root=Path('results/slam_benchmark')):
    with (root/'summary.csv').open(encoding='utf-8-sig', newline='') as stream:
        summaries = list(csv.DictReader(stream))
    assert len(summaries) == 6, 'SLAM 요약 중복 또는 누락'
    assert {(r['scene'], int(r['seed'])) for r in summaries} == {(s,n) for s in ('rectangle','notch') for n in (0,1,7)}
    count = 0
    for summary in summaries:
        folder = root/f"{summary['scene']}_{summary['seed']}"
        data = json.loads((folder/'slam.json').read_text(encoding='utf-8'))
        for name, column in [('slam','slam_rmse_cm'), ('odometry','odometry_rmse_cm')]:
            error = math.sqrt(sum(sum((r[name][i]-r['truth'][i])**2 for i in (0,1)) for r in data['records'])/len(data['records']))*15
            assert math.isclose(error, float(summary[column]), abs_tol=1e-9)
        rows = [list(row) for row in data['ground_truth']]
        rows[7][6] = 'S'
        truth = Grid.parse('\n'.join(''.join(row) for row in rows))
        world = World(truth, Robot())
        with (folder/'cleaning/cleaning.csv').open(encoding='utf-8-sig', newline='') as stream:
            cleaning = list(csv.DictReader(stream))
        assert len(cleaning) == 8
        assert {(r['map'], r['algorithm']) for r in cleaning} == {(m,a) for m in ('ground_truth','estimated') for a in ('nearest','sweep','decomposed','decomposed_auto')}, '청소 조합 중복 또는 누락'
        for row in cleaning:
            route = json.loads((folder/f"cleaning/{row['map']}_{row['algorithm']}.json").read_text(encoding='utf-8'))
            path = [tuple(p) for p in route['path']]
            safe = [path[0]]
            collision = False
            for a,b in zip(path, path[1:]):
                if not disk_segment_safe(truth, Robot(), a,b):
                    collision = True
                    break
                safe.append(b)
            covered = set().union(*(world.footprint.get(p, set()) for p in safe))
            assert math.isclose(len(covered & world.target)/len(world.target), float(row['true_coverage']), abs_tol=1e-9)
            assert (row['status'] == 'collision') == collision
            assert int(row['safe_moves']) == len(safe)-1
            count += 1
    print(f'SLAM 6회 위치 오차 및 청소 경로 {count}개 독립 재검사 통과')
    return summaries


if __name__ == '__main__':
    audit()
