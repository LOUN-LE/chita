# mpc_controller — D-Racer MPC 자율주행 노드

## 파일 구조

```
chita/
├── MPC.h           # MPC 파라미터/결과 구조체 + 클래스 선언
├── MPC.cpp         # Ipopt/CppAD 기반 MPC 솔버 구현
├── mpc_node.cpp    # ROS2 노드 (odom 구독 → ackermann_cmd 퍼블리시)
├── CMakeLists.txt
├── package.xml
└── global_path.csv # (직접 생성) x,y,psi 컬럼 CSV
```

## 핵심 로직 요약

### 1. 로컬 윈도우 탐색 `find_closest_index()`
- 전체 배열을 순회하지 않고 `[current_index, current_index + window]` 범위만 검색
- 교차로 역행 방지 + O(window) ≈ O(1) 성능
- 배열 끝 도달 시 `% size` 모듈로 순환

### 2. FSM (인덱스 기반 상태 머신)
```
인덱스 0   ~ 10%  : ref_v = 0.8 m/s  (서행 출발)
인덱스 10% ~ 25%  : ref_v = 1.8 m/s  (직진 고속)
인덱스 25% ~ 35%  : ref_v = 0.9 m/s  (1번 코너 감속)
인덱스 35% ~ 55%  : ref_v = 2.0 m/s  (직진 고속)
인덱스 55% ~ 65%  : ref_v = 0.9 m/s  (2번 코너 감속)
인덱스 65% ~ 80%  : ref_v = 1.8 m/s  (직진 고속)
인덱스 80% ~ 100% : ref_v = 1.0 m/s  (피니시 감속)
```
→ `update_fsm()` 함수에서 비율 대신 절대 인덱스로 바꿔도 됩니다.

### 3. MPC 경로 절삭
- `current_index`부터 `N+3`개 waypoint 추출
- 차량 로컬 좌표계(차량=원점, 방향=0)로 변환
- 3차 다항식 피팅 후 MPC 솔버 입력

## 의존성 설치 (Ubuntu)

```bash
sudo apt install coinor-libipopt-dev   # Ipopt
sudo apt install ros-humble-ackermann-msgs
# CppAD는 헤더 전용 → apt install cppad
sudo apt install cppad
```

## 빌드 및 실행

```bash
# workspace/src 에 chita 폴더를 위치 후:
cd ~/ros2_ws
colcon build --packages-select mpc_controller
source install/setup.bash

ros2 run mpc_controller mpc_node \
  --ros-args \
  -p waypoint_file:=/path/to/global_path.csv \
  -p mpc_N:=10 \
  -p mpc_dt:=0.05 \
  -p mpc_Lf:=0.27 \
  -p window:=20
```

## global_path.csv 형식

```
x,y,psi
0.0,0.0,0.0
0.1,0.0,0.0
...
```
