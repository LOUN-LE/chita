#pragma once

#include <vector>

// ════════════════════════════════════════════
//  MPC 파라미터 구조체
// ════════════════════════════════════════════
struct MPCConfig {
    int    N        = 10;     // 예측 지평(Prediction Horizon) 스텝 수
    double dt       = 0.05;   // 타임스텝 [s]
    double Lf       = 0.27;   // 차량 앞 축거 [m]  (D-Racer RC카 기준)
    double ref_v    = 1.0;    // 목표 속도 [m/s] — FSM에 의해 덮어씌워짐
    double ref_cte  = 0.0;
    double ref_epsi = 0.0;

    // 비용 함수 가중치
    double w_cte    = 2000.0;
    double w_epsi   = 2000.0;
    double w_v      = 1.0;
    double w_delta  = 5.0;
    double w_a      = 5.0;
    double w_ddelta = 200.0;
    double w_da     = 10.0;
};

// ════════════════════════════════════════════
//  MPC 솔버 결과 구조체
// ════════════════════════════════════════════
struct MPCResult {
    double steering = 0.0;   // 조향각 [rad]
    double throttle = 0.0;   // 스로틀 [-1, 1]
    std::vector<double> mpc_x;
    std::vector<double> mpc_y;
};

// ════════════════════════════════════════════
//  MPC 클래스 선언
// ════════════════════════════════════════════
class MPC {
public:
    explicit MPC(const MPCConfig& cfg);

    /**
     * @param state   [x, y, psi, v, cte, epsi]
     * @param coeffs  로컬 경로 다항식 계수 (3차)
     */
    MPCResult solve(const std::vector<double>& state,
                    const std::vector<double>& coeffs);

private:
    MPCConfig cfg_;
};
