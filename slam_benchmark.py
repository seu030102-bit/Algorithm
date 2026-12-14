"""미리 고정한 두 환경과 세 시드 전체 결과를 남긴다. 좋은 실행만 고르지 않는다."""
from pathlib import Path
import csv
import statistics
from slam_demo import run
from vacuum.experiment import write_csv


def write_report(output, summaries):
    """현재 실행의 CSV로 보고서를 갱신한다. 예전 수치를 복사하지 않는다."""
    lines = ['# 간소화 2D SLAM 실측 결과', '',
             '두 환경 × 시드 0·1·7, 각 107단계입니다. 단위는 cm이며 시작 좌표계를 고정한 위치 RMSE입니다.', '',
             '| 환경 | 시드 | 이동량 누적 cm | SLAM 보정 cm | 개선 |',
             '|---|---:|---:|---:|---|']
    cleaning_rows = []
    for row in summaries:
        lines.append(f"| {row['scene']} | {row['seed']} | {float(row['odometry_rmse_cm']):.3f} | {float(row['slam_rmse_cm']):.3f} | {row['improved']} |")
        with (output / f"{row['scene']}_{row['seed']}" / 'cleaning/cleaning.csv').open(encoding='utf-8-sig', newline='') as stream:
            cleaning_rows.extend((row, item) for item in csv.DictReader(stream) if item['map'] == 'estimated')
    lines += ['', '## 추정 지도 청소 평가', '',
              '정답 환경의 청소 가능한 표본이 분모입니다. 충돌 직전까지만 평가하며 청소 중 위치 오차는 별도 적용하지 않습니다.', '',
              '| 환경 | 시드 | 전략 | 실제 청소율 | 상태 |', '|---|---:|---|---:|---|']
    for run, row in cleaning_rows:
        coverage = f"{float(row['true_coverage']):.1%}" if row['true_coverage'] else '평가 실패'
        lines.append(f"| {run['scene']} | {run['seed']} | {row['algorithm']} | {coverage} | {row['status']} |")
    before = statistics.mean(float(r['odometry_rmse_cm']) for r in summaries)
    after = statistics.mean(float(r['slam_rmse_cm']) for r in summaries)
    collisions = sum(row['status'] == 'collision' for _, row in cleaning_rows)
    lines += ['', f'실행별 RMSE 산술평균: 이동량 누적 {before:.3f}cm, 보정 {after:.3f}cm. 모든 위치 표본을 합친 RMSE와 구분합니다.',
              f'추정 지도 청소 계획 {len(cleaning_rows)}개 중 충돌 {collisions}개입니다. 평가 실패는 위 상태 열에 별도 표시합니다.',
              '', '전역 루프 폐쇄·자동 탐색·청소 중 위치 오차는 포함하지 않습니다. 다른 환경에서의 개선이나 무충돌을 보장하지 않습니다.',
              '저장 자료 재검사: python tools/audit_slam.py. 최신 발표자료: presentation 폴더.']
    (output / 'REPORT.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')


def main():
    output = Path('results/slam_benchmark')
    summaries = []
    for scene in ('rectangle', 'notch'):
        for seed in (0, 1, 7):
            result = run(seed, output / f'{scene}_{seed}', scene, plots=False)
            a, b = result['slam_rmse_cells'], result['odometry_rmse_cells']
            summaries.append(dict(scene=scene, seed=seed, slam_rmse_cm=a*15,
                                  odometry_rmse_cm=b*15, improved=a < b))
            write_csv(output / 'summary.csv', summaries)
    write_report(output, summaries)
    print('전체 6회 SLAM 및 48개 지도·청소 전략 조합 완료. REPORT.md 갱신')


if __name__ == '__main__':
    main()
