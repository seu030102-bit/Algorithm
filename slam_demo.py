"""간소화 2D SLAM 재현 실험. python slam_demo.py로 실행한다."""
import json
import math
import random
import argparse
from pathlib import Path
from vacuum.slam import LocalSLAM, scan, wrap


def run(seed=7, output='results/slam', scene='notch', plots=True, cleaning=True):
    rng = random.Random(seed)
    # 정답 환경은 센서와 실제 이동 시뮬레이터만 사용한다.
    rows = ['#' * 30] + ['#' + '.' * 28 + '#' for _ in range(22)] + ['#' * 30]
    if scene == 'notch':
        rows[4] = rows[4][:18] + '#####' + rows[4][23:]
    truth = (6.5, 7.5, 0.0)
    corrected = LocalSLAM(30, 24, truth)
    odometry = LocalSLAM(30, 24, truth)
    initial_scan = scan(rows, truth, noise=0.02, rng=rng)
    corrected.update((0, 0, 0), initial_scan)
    odometry.update((0, 0, 0), initial_scan, False)
    records = []
    # 고정 명령 경로: 정답 위치를 보고 목표를 정하지 않는다. 청소 성능 비교와 별개인 센서 실험이다.
    commands = [(0.4, 0)] * 32 + [(0, math.pi/2)] + [(0.4, 0)] * 20
    commands += [(0, math.pi/2)] + [(0.4, 0)] * 32 + [(0, math.pi/2)] + [(0.4, 0)] * 20
    for distance, turn in commands:
        x, y, angle = truth
        truth = (x + distance * math.cos(angle), y + distance * math.sin(angle), wrap(angle + turn))
        motion = (distance * 1.025 + rng.gauss(0, 0.015) if distance else 0,
                  0, turn + rng.gauss(0, 0.008))
        ranges = scan(rows, truth, noise=0.02, rng=rng)
        estimate = corrected.update(motion, ranges)
        baseline = odometry.update(motion, ranges, False)
        records.append(dict(truth=truth, slam=estimate, odometry=baseline))
    def rmse(key):
        return math.sqrt(sum(sum((r[key][i] - r['truth'][i])**2 for i in (0,1)) for r in records) / len(records))
    result = dict(seed=seed, scene=scene, unit='grid cell', resolution_m=0.15, steps=len(records),
                  slam_rmse_cells=rmse('slam'), odometry_rmse_cells=rmse('odometry'), records=records,
                  estimated_log_odds=corrected.odds, ground_truth=rows,
                  limitations=['지역 scan-to-map 보정', '루프 폐쇄 없음', '고정 탐색 명령', '청소 실행 시 위치 오차는 추가하지 않음'])
    folder = Path(output)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'slam.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    if cleaning:
        from vacuum.slam_cleaning import compare_cleaning
        result['cleaning'] = compare_cleaning(corrected.odds, rows, (7, 6), folder / 'cleaning')
    if plots:
        plot(result, folder)
    (folder / 'slam.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ('records','estimated_log_odds','ground_truth','cleaning')}, ensure_ascii=False))
    return result


def plot(result, folder):
    import matplotlib.pyplot as plt
    records = result['records']
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    axes[0].imshow(result['estimated_log_odds'], cmap='gray_r', vmin=-4, vmax=4, extent=(0,30,24,0))
    axes[0].set_title('Estimated occupancy (gray = unknown)')
    for key, label in [('truth','Ground truth'), ('odometry','Odometry'), ('slam','Local SLAM')]:
        axes[1].plot([r[key][0] for r in records], [r[key][1] for r in records], label=label)
    axes[1].invert_yaxis()
    axes[1].axis('equal')
    axes[1].legend()
    axes[1].set_title('Position comparison (grid cells)')
    fig.tight_layout()
    fig.savefig(folder / 'comparison.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='간소화 2D SLAM과 청소 경로 비교')
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--scene', choices=['rectangle', 'notch'], default='notch')
    parser.add_argument('--output', default='results/slam')
    parser.add_argument('--no-plots', action='store_true')
    args = parser.parse_args()
    run(args.seed, args.output, args.scene, not args.no_plots)
