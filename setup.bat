@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo Python 실행 환경을 준비합니다.
if not exist ".venv\Scripts\python.exe" (
    py -3 -m venv .venv
    if errorlevel 1 goto error
)
".venv\Scripts\python.exe" -m pip install -r requirements.txt
if errorlevel 1 goto error
echo 설치 완료. run.bat를 실행하세요.
pause
exit /b 0
:error
echo 설치하지 못했습니다. Python 3.10 이상 설치 여부와 인터넷 연결을 확인하세요.
pause
exit /b 1
