# 간소화 2D SLAM 실측 결과

두 환경 × 시드 0·1·7, 각 107단계입니다. 단위는 cm이며 시작 좌표계를 고정한 위치 RMSE입니다.

| 환경 | 시드 | 이동량 누적 cm | SLAM 보정 cm | 개선 |
|---|---:|---:|---:|---|
| rectangle | 0 | 3.983 | 1.000 | True |
| rectangle | 1 | 6.896 | 3.636 | True |
| rectangle | 7 | 4.822 | 1.534 | True |
| notch | 0 | 3.983 | 1.154 | True |
| notch | 1 | 6.896 | 0.888 | True |
| notch | 7 | 4.822 | 0.993 | True |

## 추정 지도 청소 평가

정답 환경의 청소 가능한 표본이 분모입니다. 충돌 직전까지만 평가하며 청소 중 위치 오차는 별도 적용하지 않습니다.

| 환경 | 시드 | 전략 | 실제 청소율 | 상태 |
|---|---:|---|---:|---|
| rectangle | 0 | nearest | 92.6% | complete |
| rectangle | 0 | sweep | 92.6% | complete |
| rectangle | 0 | decomposed | 92.6% | complete |
| rectangle | 0 | decomposed_auto | 92.6% | complete |
| rectangle | 1 | nearest | 90.7% | complete |
| rectangle | 1 | sweep | 90.7% | complete |
| rectangle | 1 | decomposed | 90.7% | complete |
| rectangle | 1 | decomposed_auto | 90.7% | complete |
| rectangle | 7 | nearest | 93.1% | complete |
| rectangle | 7 | sweep | 93.1% | complete |
| rectangle | 7 | decomposed | 93.1% | complete |
| rectangle | 7 | decomposed_auto | 93.1% | complete |
| notch | 0 | nearest | 88.6% | complete |
| notch | 0 | sweep | 88.6% | complete |
| notch | 0 | decomposed | 88.6% | complete |
| notch | 0 | decomposed_auto | 88.6% | complete |
| notch | 1 | nearest | 88.5% | complete |
| notch | 1 | sweep | 88.5% | complete |
| notch | 1 | decomposed | 88.5% | complete |
| notch | 1 | decomposed_auto | 88.5% | complete |
| notch | 7 | nearest | 91.3% | complete |
| notch | 7 | sweep | 91.3% | complete |
| notch | 7 | decomposed | 91.3% | complete |
| notch | 7 | decomposed_auto | 91.3% | complete |

실행별 RMSE 산술평균: 이동량 누적 5.234cm, 보정 1.534cm. 모든 위치 표본을 합친 RMSE와 구분합니다.
추정 지도 청소 계획 24개 중 충돌 0개입니다. 평가 실패는 위 상태 열에 별도 표시합니다.

전역 루프 폐쇄·자동 탐색·청소 중 위치 오차는 포함하지 않습니다. 다른 환경에서의 개선이나 무충돌을 보장하지 않습니다.
저장 자료 재검사: python tools/audit_slam.py. 최신 발표자료: presentation 폴더.
