@echo off
chcp 65001 >nul
REM 신호등 사진 라벨링 실행 (labelImg, YOLO 포맷)
cd /d "%~dp0"
if not exist labels mkdir labels

REM opencv 와 PyQt5 의 Qt 플러그인 충돌 방지 - PyQt5 경로 지정
for /f "delims=" %%i in ('python -c "import PyQt5,os;print(os.path.join(os.path.dirname(PyQt5.__file__),'Qt5','plugins','platforms'))"') do set "QT_QPA_PLATFORM_PLUGIN_PATH=%%i"

echo ================================================
echo  labelImg 실행 - 신호등 라벨링
echo  이미지: images\   라벨저장: labels\
echo ================================================
echo  [사용법]
echo   - 좌측 저장포맷이 'YOLO'인지 확인 (아니면 버튼 클릭해서 YOLO 로 변경)
echo   - W: 박스 그리기   D: 다음   A: 이전   Ctrl+S: 저장
echo   - 이번 사진: 빨간불=red_light / 초록불=green_light
echo ================================================
labelImg images classes.txt labels
pause
