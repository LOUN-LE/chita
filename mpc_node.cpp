/**
 * mpc_node.cpp — ROS2 MPC 자율주행 노드
 *
 * ┌─ Subscribe ─────────────────────────────────┐
 * │  /odom  (nav_msgs/Odometry)                 │
 * └─────────────────────────────────────────────┘
 * ┌─ Publish ───────────────────────────────────┐
 * │  /ackermann_cmd  (ackermann_msgs/AckermannDriveStamped) │
 * └─────────────────────────────────────────────┘
 *
 * 주요 로직:
 *   1) find_closest_index()  — 로컬 윈도우(20개) 검색으로 O(1) 근사
 *   2) FSM                   — current_index 구간별 ref_v 조정
 *   3) MPC 경로 절삭          — N 스텝만큼 waypoint 추출 → 다항식 피팅
 *   4) MPC 솔버 실행          — 조향/스로틀 퍼블리시
 */

#include "MPC.h"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>

#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <stdexcept>

// ════════════════════════════════════════════════
//  데이터 구조
// ════════════════════════════════════════════════

struct Waypoint {
    double x;
    double y;
    double psi;  // 진행 방향 [rad]
};

// ════════════════════════════════════════════════
//  CSV 로더  (x,y,psi 컬럼 순서 가정)
// ════════════════════════════════════════════════

std::vector<Waypoint> load_waypoints(const std::string& path) {
    std::vector<Waypoint> wp;
    std::ifstream f(path);
    if (!f.is_open()) {
        throw std::runtime_error("Cannot open waypoint file: " + path);
    }
    std::string line;
    std::getline(f, line);  // 헤더 스킵
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string tok;
        Waypoint w;
        std::getline(ss, tok, ','); w.x   = std::stod(tok);
        std::getline(ss, tok, ','); w.y   = std::stod(tok);
        std::getline(ss, tok, ','); w.psi = std::stod(tok);
        wp.push_back(w);
    }
    return wp;
}

// ════════════════════════════════════════════════
//  다항식 피팅 (Eigen 최소제곱, 3차)
// ════════════════════════════════════════════════

Eigen::VectorXd polyfit(const Eigen::VectorXd& xv,
                         const Eigen::VectorXd& yv, int order = 3) {
    assert(xv.size() == yv.size());
    Eigen::MatrixXd A(xv.size(), order + 1);
    for (int i = 0; i < xv.size(); ++i) {
        A(i, 0) = 1.0;
        for (int j = 1; j <= order; ++j)
            A(i, j) = A(i, j - 1) * xv(i);
    }
    return A.householderQr().solve(yv);
}

// ════════════════════════════════════════════════
//  MPC 노드
// ════════════════════════════════════════════════

class MPCNode : public rclcpp::Node {
public:
    MPCNode() : Node("mpc_node") {

        // ── 파라미터 선언 ────────────────────────
        this->declare_parameter<std::string>(
            "waypoint_file", "global_path.csv");
        this->declare_parameter<int>   ("mpc_N",   10);
        this->declare_parameter<double>("mpc_dt",  0.05);
        this->declare_parameter<double>("mpc_Lf",  0.27);
        this->declare_parameter<int>   ("window",  20);    // 로컬 윈도우 크기

        // ── 파라미터 읽기 ────────────────────────
        std::string wp_file = this->get_parameter("waypoint_file").as_string();
        cfg_.N   = this->get_parameter("mpc_N").as_int();
        cfg_.dt  = this->get_parameter("mpc_dt").as_double();
        cfg_.Lf  = this->get_parameter("mpc_Lf").as_double();
        window_  = this->get_parameter("window").as_int();

        // ── 전역 경로 로드 ───────────────────────
        global_path_ = load_waypoints(wp_file);
        if (global_path_.empty()) {
            RCLCPP_FATAL(this->get_logger(), "Waypoint file is empty!");
            throw std::runtime_error("Empty waypoint file");
        }
        RCLCPP_INFO(this->get_logger(),
            "Loaded %zu waypoints from %s",
            global_path_.size(), wp_file.c_str());

        // ── MPC 솔버 초기화 ──────────────────────
        mpc_ = std::make_unique<MPC>(cfg_);

        // ── ROS2 통신 설정 ───────────────────────
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&MPCNode::odom_callback, this, std::placeholders::_1));

        cmd_pub_ = this->create_publisher<
            ackermann_msgs::msg::AckermannDriveStamped>(
            "/ackermann_cmd", 10);

        RCLCPP_INFO(this->get_logger(), "MPCNode ready.");
    }

private:
    // ──────────────────────────────────────────────
    //  멤버 변수
    // ──────────────────────────────────────────────
    std::vector<Waypoint>   global_path_;
    MPCConfig               cfg_;
    std::unique_ptr<MPC>    mpc_;
    int                     window_;

    int    current_index_ = 0;
    double px_ = 0, py_ = 0, psi_ = 0, v_ = 0;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr      odom_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_pub_;

    // ──────────────────────────────────────────────
    //  1) 로컬 윈도우 가장 가까운 인덱스 탐색
    //     current_index_ 부터 +window_ 범위만 검색 → O(window_) ≈ O(1)
    //     모듈로 연산으로 배열 끝 순환 처리
    // ──────────────────────────────────────────────
    int find_closest_index(double x, double y) const {
        const int sz = static_cast<int>(global_path_.size());
        int   best_idx  = current_index_;
        double best_dist = std::numeric_limits<double>::max();

        for (int i = 0; i <= window_; ++i) {
            int idx = (current_index_ + i) % sz;
            const auto& wp = global_path_[idx];
            double dx   = wp.x - x;
            double dy   = wp.y - y;
            double dist = dx*dx + dy*dy;   // 제곱 거리 (sqrt 생략)
            if (dist < best_dist) {
                best_dist = dist;
                best_idx  = idx;
            }
        }
        return best_idx;
    }

    // ──────────────────────────────────────────────
    //  2) 인덱스 기반 FSM — ref_v 설정
    //     ※ 실제 트랙 구간에 맞게 숫자를 조정하세요.
    // ──────────────────────────────────────────────
    void update_fsm(int idx) {
        const int sz = static_cast<int>(global_path_.size());

        if (idx < static_cast<int>(sz * 0.10)) {
            // 구간 0: 출발 ~ 10%  — 서행 가속 구간
            cfg_.ref_v = 0.8;
        } else if (idx < static_cast<int>(sz * 0.25)) {
            // 구간 1: 10~25%     — 직진 고속 구간
            cfg_.ref_v = 1.8;
        } else if (idx < static_cast<int>(sz * 0.35)) {
            // 구간 2: 25~35%     — 1번 코너 감속 구간
            cfg_.ref_v = 0.9;
        } else if (idx < static_cast<int>(sz * 0.55)) {
            // 구간 3: 35~55%     — 직진 고속 구간
            cfg_.ref_v = 2.0;
        } else if (idx < static_cast<int>(sz * 0.65)) {
            // 구간 4: 55~65%     — 2번 코너 감속 구간
            cfg_.ref_v = 0.9;
        } else if (idx < static_cast<int>(sz * 0.80)) {
            // 구간 5: 65~80%     — 직진 고속 구간
            cfg_.ref_v = 1.8;
        } else {
            // 구간 6: 80~100%    — 피니시 감속 구간
            cfg_.ref_v = 1.0;
        }

        // MPC 솔버 재생성 (ref_v 변경 반영)
        mpc_ = std::make_unique<MPC>(cfg_);
    }

    // ──────────────────────────────────────────────
    //  3) MPC 경로 절삭 + 좌표 변환
    //     current_index 부터 N 개 waypoint 추출 →
    //     차량 로컬 좌표계로 변환 → 다항식 피팅
    // ──────────────────────────────────────────────
    Eigen::VectorXd extract_and_fit() {
        const int sz = static_cast<int>(global_path_.size());
        const int N  = cfg_.N;

        // N+3 개 포인트 사용 (다항식 피팅 안정성)
        int sample = std::min(N + 3, sz);

        Eigen::VectorXd ptsx_local(sample);
        Eigen::VectorXd ptsy_local(sample);

        double cos_psi = std::cos(-psi_);
        double sin_psi = std::sin(-psi_);

        for (int i = 0; i < sample; ++i) {
            int   idx = (current_index_ + i) % sz;
            double dx  = global_path_[idx].x - px_;
            double dy  = global_path_[idx].y - py_;

            // 차량 좌표계로 회전 변환
            ptsx_local(i) = dx * cos_psi - dy * sin_psi;
            ptsy_local(i) = dx * sin_psi + dy * cos_psi;
        }

        return polyfit(ptsx_local, ptsy_local, 3);
    }

    // ──────────────────────────────────────────────
    //  오도메트리 콜백 — 메인 제어 루프
    // ──────────────────────────────────────────────
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {

        // ── 현재 상태 파싱 ────────────────────────
        px_ = msg->pose.pose.position.x;
        py_ = msg->pose.pose.position.y;

        // 쿼터니언 → yaw 변환
        const auto& q = msg->pose.pose.orientation;
        psi_ = std::atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z));

        v_ = std::hypot(msg->twist.twist.linear.x,
                        msg->twist.twist.linear.y);

        // ── 1) 가장 가까운 waypoint 갱신 ─────────
        current_index_ = find_closest_index(px_, py_);

        RCLCPP_DEBUG(this->get_logger(),
            "current_index=%d  pos=(%.2f, %.2f)  v=%.2f",
            current_index_, px_, py_, v_);

        // ── 2) FSM: 구간별 목표 속도 설정 ────────
        update_fsm(current_index_);

        // ── 3) MPC 경로 절삭 + 다항식 피팅 ───────
        Eigen::VectorXd coeffs = extract_and_fit();

        // 로컬 좌표계 기준 초기 상태 (차량은 원점, 방향=0)
        double cte  =  coeffs[0];                      // f(0) - 0
        double epsi = -std::atan(coeffs[1]);            // -atan(f'(0))

        std::vector<double> state = {
            0.0, 0.0, 0.0, v_, cte, epsi
        };
        std::vector<double> coeff_vec(coeffs.data(),
                                       coeffs.data() + coeffs.size());

        // ── 4) MPC 솔버 ───────────────────────────
        MPCResult res = mpc_->solve(state, coeff_vec);

        // ── 5) 제어 명령 퍼블리시 ─────────────────
        ackermann_msgs::msg::AckermannDriveStamped cmd;
        cmd.header.stamp    = this->get_clock()->now();
        cmd.header.frame_id = "base_link";

        // 조향각: MPC 결과 (rad) → 그대로 전달
        // (드라이버 레벨에서 단위 변환 필요 시 여기서 처리)
        cmd.drive.steering_angle = static_cast<float>(res.steering);

        // 스로틀: [-1,1] 범위 → speed 명령 [m/s] 로 환산
        cmd.drive.speed = static_cast<float>(
            cfg_.ref_v * std::max(-1.0, std::min(1.0, res.throttle)));

        cmd_pub_->publish(cmd);

        RCLCPP_DEBUG(this->get_logger(),
            "FSM ref_v=%.2f  steer=%.3f  speed=%.3f",
            cfg_.ref_v, res.steering, cmd.drive.speed);
    }
};

// ════════════════════════════════════════════════
//  main
// ════════════════════════════════════════════════
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<MPCNode>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("main"), "%s", e.what());
    }
    rclcpp::shutdown();
    return 0;
}
