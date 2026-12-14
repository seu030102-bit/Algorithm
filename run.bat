@echo off
chcp 65001 >nul
cd /d "%~dp0"
set PYTHONIOENCODING=utf-8
if not exist ".venv\Scripts\python.exe" (
    echo 먼저 setup.bat를 실행하세요.
    pause
    exit /b 1
)
:menu
echo.
echo 로봇청소기 구역 분할과 회전 비용 비교
echo 1. 저장된 경로 재생 화면 열기
echo 2. 가구 방 데모 다시 실행
echo 3. 전체 156회 실험 다시 실행
echo 4. 알고리즘 테스트
echo 5. 저장된 실험 결과 재검사
echo 6. 종료
echo 7. 저장된 SLAM·청소 비교 화면 열기
echo 8. SLAM 데모 다시 실행
echo 9. SLAM 전체 6회 실험 다시 실행
set "choice="
set /p "choice=번호를 입력하세요: "
if "%choice%"=="1" goto viewer
if "%choice%"=="2" goto demo
if "%choice%"=="3" goto benchmark
if "%choice%"=="4" goto tests
if "%choice%"=="5" goto audit
if "%choice%"=="6" exit /b 0
if "%choice%"=="7" goto slamviewer
if "%choice%"=="8" goto slamdemo
if "%choice%"=="9" goto slambenchmark
echo 1부터 9까지 입력하세요.
goto menu
:viewer
if not exist "results\benchmark\viewer.html" (
    echo 저장된 결과가 없습니다. 전체 실험을 먼저 실행하세요.
    goto menu
)
start "" "results\benchmark\viewer.html"
goto menu
:demo
".venv\Scripts\python.exe" robot_vacuum.py demo
if errorlevel 1 echo 실행 중 오류가 발생했습니다.
goto menu
:benchmark
".venv\Scripts\python.exe" robot_vacuum.py benchmark
if errorlevel 1 echo 실행 중 오류가 발생했습니다.
goto menu
:tests
".venv\Scripts\python.exe" -m unittest discover -s tests -v
goto menu
:audit
".venv\Scripts\python.exe" tools\audit_results.py
goto menu
:slamviewer
start "" "results\slam\cleaning\viewer.html"
goto menu
:slamdemo
".venv\Scripts\python.exe" slam_demo.py
if errorlevel 1 echo 실행 중 오류가 발생했습니다.
goto menu
:slambenchmark
".venv\Scripts\python.exe" slam_benchmark.py
if errorlevel 1 echo 실행 중 오류가 발생했습니다.
goto menu
