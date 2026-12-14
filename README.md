# 구역 분할과 회전 비용을 고려한 로봇청소기 청소 경로 최적화

로봇청소기의 몸체 크기, 브러시 청소 폭, 왕복 주행, 회전 시간, 도크 복귀를 반영한 Python 프로젝트입니다. **어떤 방 구조에서 구역 분할이 유리한지, 이동 거리와 회전을 함께 고려하면 경로가 어떻게 달라지는지** 비교합니다.

LG의 구역별 지그재그 청소와 로보락의 S자 청소라는 공개된 동작을 참고했습니다. 제조사 내부 알고리즘을 복제한 프로그램은 아닙니다. Boustrophedon 분할을 격자에 적용한 연구용 구현입니다. [출처와 연결 관계](docs/REFERENCES.md)

## 바로 보기

**데모 영상:** [YouTube — robot vacuum coverage / SLAM demo](https://youtu.be/uhcsxxtnsCY?si=wgX-O9leIK2vziO5)

**SLAM 확장:** [간소화 2D SLAM 설명](docs/SLAM.md). 가상 라이다·이동 오차·지역 위치 보정·점유 지도 갱신을 추가했습니다. 추정 지도에서 기존 네 청소 전략을 실행하고, 정답 환경에서 충돌과 실제 청소율을 별도로 평가합니다. 기존 156회 실험과 분리된 실험이며 전역 루프 폐쇄는 포함하지 않습니다.

`run.bat`의 7번은 저장된 SLAM 청소 비교 화면, 8번은 SLAM 데모, 9번은 두 환경·세 시드 전체 실험입니다. 화면의 청소율은 계획 지도 기준이므로 실제 정답 환경 청소율과 충돌 여부는 `results/slam/cleaning/cleaning.csv`에서 함께 확인하세요.

**[경로 재생 화면 열기](results/benchmark/viewer.html)**: 파일을 더블 클릭하면 인터넷 없이 브라우저에서 볼 수 있습니다. 지도와 전략을 선택하고 재생 버튼을 누르세요.

![기본 지도 비교](results/benchmark/comparison.png)

## 실행

Windows와 Python 3.10 이상을 사용합니다. Python 설치 후 `setup.bat`를 한 번 실행하고, `run.bat`에서 메뉴를 고릅니다. 기존 가상환경과 실험 결과가 포함된 설치에서는 바로 `run.bat`를 사용할 수 있습니다.

```powershell
cd C:\Users\seu03\Algorithm
.\.venv\Scripts\python.exe robot_vacuum.py demo
.\.venv\Scripts\python.exe robot_vacuum.py benchmark
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe tools/audit_results.py
```

Matplotlib 없이 핵심 실행과 HTML 재생 화면만 만들려면 `--no-plots`를 붙입니다. 전체 실험은 156회이며 컴퓨터에 따라 수십 초 이상 걸릴 수 있습니다. 빠른 점검은 `benchmark --quick --repeats 1 --output results/quick`으로 실행합니다.

## 비교 대상

| 이름 | 구현 | 비교 목적 |
|---|---|---|
| 가까운 미청소 위치 `nearest` | BFS로 가까운 청소 가능 위치 선택, 방향 상태 A*로 연결 | 단순한 근거리 선택의 기준 |
| 전체 왕복 `sweep` | 전체 지도에 가로 띠 생성, 장애물로 끊긴 띠를 A*로 연결 | 규칙적인 왕복 청소의 효과 |
| 구역 분할 왕복 `decomposed` | 갈라짐·합쳐짐을 기준으로 분할, 각 구역을 가로 왕복 | 분할 자체의 효과 |
| 구역 분할과 방향 선택 `decomposed_auto` | 같은 구역에서 8개 왕복 방향·시작 순서 후보 비교 | 방향 선택을 추가했을 때의 효과 |

세 기본 전략에 확장 한 가지를 더했습니다. 모든 전략이 같은 몸체·브러시·A* 비용 모델을 사용하고, 놓친 면적의 보충 청소와 마지막 도크 복귀를 결과에 포함합니다. 무작위 이동과 완전 순열 탐색은 새 비교에서 제외했습니다.

## 무엇이 현실적인가

- 몸체는 반경 18cm의 원입니다. 장애물 사각형과의 거리를 검사해 몸체가 들어가지 못하는 위치와 이동을 막습니다.
- 청소 폭은 36cm입니다. 로봇 중심이 직접 방문하지 않은 바닥도 브러시가 덮으면 청소로 계산합니다.
- 지도 한 칸은 15cm이고, 청소 면적은 격자 중심 표본을 이용한 근사값입니다.
- 예상 작업 시간은 `이동 거리 / 0.25m/s + 90도 회전 단위 수 × 1초`입니다. 180도 전환은 2단위입니다.
- 청소 가능 면적과 몸체·브러시가 닿지 못하는 면적을 함께 기록합니다.
- 현재 위치와 정적 지도는 정확히 알고 있다고 가정합니다. SLAM, 실제 흡입 물리, 충전 중단·재개는 포함하지 않습니다.

초기 방향은 자유이며 최초 회전은 부과하지 않습니다. 회전하는 원형 몸체는 제자리에서 방향을 바꿀 수 있다고 가정합니다. 속도와 회전 시간은 제품 실측값이 아닌 실험 설정입니다.

## 실험 및 결론

직사각형, ㄱ자, 가구, 여러 방 구조에 각각 3개 크기 변형을 적용한 **12개 지도**입니다. 4개 전략을 3회씩 실행한 144회에, 4개 기본 지도에서 방향 선택 전략이 회전 비용을 무시하게 한 12회를 더해 **총 156회**를 실행했습니다. 같은 결정적 경로의 반복은 계산 시간의 중앙값을 구하기 위한 것입니다.

여러 방 기본 지도에서 전체 왕복은 예상 615.2초, 구역 분할 왕복은 479.2초, 방향 선택 확장은 455.6초였습니다. 반면 가구 기본 지도에서는 가까운 미청소 위치가 499.8초로 방향 선택 확장 534.0초보다 빨랐습니다. **방 구조와 구역 연결 비용에 따라 유리한 전략이 달라졌으며, 분할이나 방향 선택이 항상 이기지는 않았습니다.**

[전체 실측 보고서](results/benchmark/REPORT.md) · [초보자용 설명](docs/BEGINNER_REPORT.md) · [구현 원리와 복잡도](docs/ALGORITHMS.md) · [실험 계획](docs/EXPERIMENTS.md) · [검증 기록](docs/VERIFICATION.md)

[최신 발표 PPT·대본·영상 안내](docs/PRESENTATION.md)

## 폴더 구성

```text
robot_vacuum.py           실행 입구
vacuum/model.py          지도·원형 몸체 충돌·브러시 면적
vacuum/search.py         위치와 방향을 함께 탐색하는 A*
vacuum/decomposition.py  갈라짐·합쳐짐 기반 구역 분할
vacuum/planners.py       세 전략·방향 확장·보충·복귀·평가
vacuum/experiment.py     반복 실험·CSV·보고서·HTML 생성
vacuum/visuals.py        경로와 비교 그래프
vacuum/viewer.html       저장된 실험 화면으로 연결하는 입구
vacuum/viewer_template.html  결과 생성용 화면 양식
maps/                   직접 수정할 수 있는 예시 지도
tests/                  독립 최단 비용 검증과 물리·경로 검사
tools/audit_results.py   저장된 모든 경로와 통계 재검사
docs/                   초보 보고서와 설계·실험 설명
results/benchmark/      원자료·요약·전체 경로·재생 화면
```

## 직접 만든 지도

`#`은 장애물, `.`은 바닥, `S`는 시작 도크입니다. 시작점은 몸체가 벽과 겹치지 않게 충분히 띄워야 합니다. `maps/example.txt`를 복사해 수정한 뒤 실행하세요.

```powershell
.\.venv\Scripts\python.exe robot_vacuum.py run --map maps/example.txt --algorithm decomposed_auto
# 계획할 때 회전 비용을 무시하되, 실제 평가는 기본 회전 시간으로 수행
.\.venv\Scripts\python.exe robot_vacuum.py run --map maps/example.txt --algorithm decomposed_auto --planning-turn 0 --output results/ignore_turn
```

원 제안서에서 주제를 확장하면서 실험 조건과 비교 알고리즘을 변경했습니다. 예전 159회 실험의 결과와 이번 결과를 같은 실험으로 합치지 않습니다. 코드·주석·실험 도구 작성에 OpenAI Codex의 도움을 받았으며 포함된 수치는 실제 프로그램 실행 결과입니다.
