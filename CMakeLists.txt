cmake_minimum_required(VERSION 3.8)
project(mpc_controller)

# ── 컴파일 옵션 ──────────────────────────────────
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

set(CMAKE_CXX_STANDARD 17)

# ── 의존성 패키지 ────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp      REQUIRED)
find_package(nav_msgs    REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(Eigen3      REQUIRED)

# Ipopt + CppAD (시스템 설치 필요: sudo apt install coinor-libipopt-dev cppad)
find_package(PkgConfig REQUIRED)
pkg_check_modules(IPOPT REQUIRED ipopt)

# ── 헤더 경로 ────────────────────────────────────
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}     # MPC.h 가 현재 폴더에 있으므로
  ${EIGEN3_INCLUDE_DIR}
  ${IPOPT_INCLUDE_DIRS}
)

# ── 실행 파일 빌드 ───────────────────────────────
add_executable(mpc_node
  mpc_node.cpp
  MPC.cpp
)

ament_target_dependencies(mpc_node
  rclcpp
  nav_msgs
  ackermann_msgs
)

target_link_libraries(mpc_node
  ${IPOPT_LIBRARIES}
)

# ── 설치 ─────────────────────────────────────────
install(TARGETS mpc_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
