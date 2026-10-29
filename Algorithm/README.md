# Robot Vacuum Coverage

Unity 없이 Python 표준 라이브러리만 사용하는 로봇청소기 경로 비교 프로젝트입니다. Python 3.10 이상이 필요하며 pip 설치는 없습니다.

## 중간보고서와의 연결

2026-10-01 영문 중간보고서의 선정안을 확인하여 다음 세 알고리즘을 구현했습니다.

| 알고리즘 | 역할 | 특성 |
| --- | --- | --- |
| `random` | 단순 기준선 | 유효한 상하좌우 이웃 중 균등 무작위 선택, 방문 기록을 의사결정에 사용하지 않음 |
| `greedy` | 선정 개선안 | BFS로 가장 가까운 미방문 칸을 찾아 이동, 동률 순서는 오른쪽·아래·왼쪽·위 |
| `exact` | 작은 지도 최적 기준 | BFS 거리 전처리 후 방문 순서 (N-1)!개를 열거, N≤10, 기본 5초 제한 |
| `zigzag` | 추가 예시 | 행별 왕복 순서의 미방문 목표와 BFS 우회. 장애물 분해 기반 boustrophedon 알고리즘은 아님 |

보고서의 Matplotlib 계획은 의존성 최소화를 위해 표준 라이브러리로 작성하는 SVG로 대체했습니다. 경로를 브라우저에서 열 수 있습니다.

## 실행 (프로젝트 폴더에서)

```powershell
python coverage_sim.py --algorithm greedy --size 10 --kind furnished
python coverage_sim.py --algorithm random --size 10 --kind furnished --seed 0
python coverage_sim.py --algorithm greedy --map maps/obstacles.txt
python coverage_sim.py --algorithm zigzag --size 5 --budget 24
python coverage_sim.py --algorithm exact --size 3 --timeout 5
python -m unittest discover -s tests -v
```

Windows에서 `python` 명령이 없으면 `py`로 대체하세요. `results/greedy.svg`는 브라우저에서, JSON은 편집기에서 열면 됩니다. `--output`으로 저장 폴더를 지정할 수 있습니다. 지도는 `S` 시작점 하나, `.` 빈칸, `#` 장애물로 된 직사각형 UTF-8 텍스트입니다. 좌표는 0부터 시작하는 (행, 열)입니다.

## 반복 실험

```powershell
python coverage_sim.py --benchmark
```

보고서 프로토콜대로 10×10, 20×20, 40×40 각각 열린 방·가구·출입구 지도(9개), random 시드 0–9, greedy 3회, 이동 제한 B=10N으로 비교합니다. 추가로 N=4–10의 고정된 2행 지도에서 exact와 greedy를 각각 3회 실행합니다. exact의 시간 제한은 매 실행 5초이며 N=10에서 시간 초과가 발생할 수 있습니다. 작은 지도는 단순하므로 경로 품질 일반화에 한계가 있습니다.

빠른 확인:

```powershell
python coverage_sim.py --benchmark --sizes 10 --trials 3 --timeout 0.1 --output quick_results
```

`runs.csv`는 모든 실행 원자료, `summary.csv`는 지도·알고리즘별 평균 청소율·표준편차·완료 수·시간 초과 수·완료 실행만의 평균 이동 수·중앙 계산 시간입니다. deterministic 알고리즘은 동일 경로를 3번 재실행하여 시간만 반복 측정합니다. CSV 빈 완료 이동 수는 미완료를 뜻하며 0이 아닙니다. 각 지도·알고리즘의 첫 실행 SVG/JSON, 사용 지도, Python/플랫폼/실험 설정도 저장합니다. JSON에는 매 이동의 경로와 청소율 변화가 있습니다. 원자료 시드와 지도에서 모든 경로를 재현할 수 있습니다.

## 측정 정의와 해석

- 시작 칸도 청소합니다. 청소율 = 서로 다른 방문 칸 / 시작점에서 도달 가능한 빈칸 N. 분리된 방은 분모에서 제외합니다.
- 이동은 장애물 없는 상하좌우 한 칸입니다. 시작 상태는 0회이며 종료 후 출발점 복귀 조건은 없습니다.
- 완료 즉시 정지하거나 이동 한도에서 정지합니다. 방문 중복 수 = 이동 수 + 1 - 방문 칸 수. 이동 수는 배터리 소모의 대리지표일 뿐입니다.
- 시간은 도달 가능 영역 계산과 거리 전처리를 포함하며 SVG/JSON/CSV 출력과 coverage trace 생성은 제외합니다. 실제 시간은 환경에 따라 달라집니다.
- exact는 완전 열거를 마친 경우에만 `optimal=true`입니다. 시간 초과이면 현재까지 찾은 전체 경로가 있어도 최적성이 증명되지 않습니다. 경로가 없으면 시작 칸만 반환합니다. 이동 한도에 잘린 결과도 최적이라고 표시하지 않습니다.
- Greedy는 제한 없이 실행할 경우 연결된 유한 지도에서 완료하지만 최단 경로를 보장하지 않습니다. 일반 실험의 기본 한도는 10N입니다.
- 고정된 지도와 제한된 시드의 실험입니다. 단일 실행이나 이 지도들의 결과만으로 모든 환경에서 우월하다고 결론 내리지 않습니다. SLAM·동적 장애물·회전 비용·실제 청소 물리는 모델링하지 않습니다.

## 복잡도

N개 도달 가능 칸, E개 이웃 간선에 대해 greedy는 BFS를 최대 N-1회 실행하므로 O(N(N+E)), 격자에서는 O(N²)입니다. BFS 작업 메모리는 O(N)이며 기록 경로 메모리는 이동 한도에 비례합니다. exact는 O(N²(N+E))의 쌍별 BFS 전처리와 O((N-1)!N)의 열거를 수행합니다. 본 구현은 경로 복원을 위해 쌍별 경로를 저장하므로 최악 O(N³) 메모리를 사용합니다. 시작점으로 돌아오는 순환 경로가 아닌 전체 방문 walk의 최적값을 구합니다.

## 저장소 반영

이 폴더의 `coverage_sim.py`, `tests`, `maps`, `README.md`, `.gitignore`를 Algorithm 저장소 루트로 복사하면 됩니다. `results`는 자동 생성되어 git에서 제외됩니다. 검증 후 GitHub Desktop에서 변경 파일을 확인하고 커밋·Push할 수 있습니다. 생성된 SVG/CSV를 제출하려면 필요한 결과를 별도 `examples` 폴더에 복사하여 커밋하세요.

AI assistance: ChatGPT assisted with implementation, tests, and documentation. 실행 결과와 코드 내용을 팀이 검토하여 설명할 수 있어야 합니다.
