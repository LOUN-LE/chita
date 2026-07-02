/**
 * MPC.cpp — Model Predictive Control 솔버 구현
 *
 * Ipopt + CppAD 기반 비선형 최적화.
 * 상태 벡터: [x, y, psi, v, cte, epsi]
 * 제어 벡터: [delta(조향각), a(가속도)]
 */

#include "MPC.h"

#include <cppad/cppad.hpp>
#include <cppad/ipopt/solve.hpp>
#include <cmath>
#include <iostream>

// ─────────────────────────────────────────────
//  인덱스 오프셋 헬퍼 (상태/제어 변수 평탄화)
// ─────────────────────────────────────────────
namespace {

struct VarIndex {
    size_t x, y, psi, v, cte, epsi;
    size_t delta, a;
    size_t N;

    explicit VarIndex(size_t n) : N(n) {
        x     = 0;
        y     = x     + N;
        psi   = y     + N;
        v     = psi   + N;
        cte   = v     + N;
        epsi  = cte   + N;
        delta = epsi  + N;      // 제어: N-1 개
        a     = delta + (N - 1);
    }

    size_t total_vars()  const { return a + (N - 1); }
    size_t total_constr() const { return 6 * N; }          // 6 상태 × N 스텝
};

// 다항식 평가 (3차)
template <typename T>
T polyeval(const std::vector<double>& c, T x) {
    return c[0] + c[1]*x + c[2]*x*x + c[3]*x*x*x;
}

// 다항식 미분 (1차)
template <typename T>
T polyderiv(const std::vector<double>& c, T x) {
    return c[1] + 2.0*c[2]*x + 3.0*c[3]*x*x;
}

}  // namespace

// ─────────────────────────────────────────────
//  비용 함수 + 제약 조건 Functor
// ─────────────────────────────────────────────
class FGeval {
public:
    using ADvec = CppAD::vector<CppAD::AD<double>>;

    const std::vector<double>& coeffs_;
    const MPCConfig&           cfg_;
    VarIndex                   idx_;

    FGeval(const std::vector<double>& coeffs, const MPCConfig& cfg)
        : coeffs_(coeffs), cfg_(cfg), idx_(cfg.N) {}

    void operator()(ADvec& fg, const ADvec& vars) {
        const size_t N  = cfg_.N;
        const double dt = cfg_.dt;
        const double Lf = cfg_.Lf;

        // ── 비용 함수 (fg[0]) ──────────────────
        fg[0] = 0.0;

        for (size_t t = 0; t < N; ++t) {
            fg[0] += cfg_.w_cte  * CppAD::pow(vars[idx_.cte  + t] - cfg_.ref_cte,  2);
            fg[0] += cfg_.w_epsi * CppAD::pow(vars[idx_.epsi + t] - cfg_.ref_epsi, 2);
            fg[0] += cfg_.w_v    * CppAD::pow(vars[idx_.v    + t] - cfg_.ref_v,    2);
        }
        for (size_t t = 0; t < N - 1; ++t) {
            fg[0] += cfg_.w_delta * CppAD::pow(vars[idx_.delta + t], 2);
            fg[0] += cfg_.w_a     * CppAD::pow(vars[idx_.a     + t], 2);
        }
        for (size_t t = 0; t < N - 2; ++t) {
            fg[0] += cfg_.w_ddelta * CppAD::pow(
                vars[idx_.delta + t + 1] - vars[idx_.delta + t], 2);
            fg[0] += cfg_.w_da * CppAD::pow(
                vars[idx_.a + t + 1] - vars[idx_.a + t], 2);
        }

        // ── 초기 상태 제약 (fg[1] ~ fg[6]) ────
        fg[1 + idx_.x]    = vars[idx_.x];
        fg[1 + idx_.y]    = vars[idx_.y];
        fg[1 + idx_.psi]  = vars[idx_.psi];
        fg[1 + idx_.v]    = vars[idx_.v];
        fg[1 + idx_.cte]  = vars[idx_.cte];
        fg[1 + idx_.epsi] = vars[idx_.epsi];

        // ── 키네마틱 모델 제약 ────────────────
        for (size_t t = 1; t < N; ++t) {
            // t 시점 상태
            auto x1   = vars[idx_.x    + t];
            auto y1   = vars[idx_.y    + t];
            auto psi1 = vars[idx_.psi  + t];
            auto v1   = vars[idx_.v    + t];
            auto cte1 = vars[idx_.cte  + t];
            auto eps1 = vars[idx_.epsi + t];

            // t-1 시점 상태 + 제어
            auto x0   = vars[idx_.x    + t - 1];
            auto y0   = vars[idx_.y    + t - 1];
            auto psi0 = vars[idx_.psi  + t - 1];
            auto v0   = vars[idx_.v    + t - 1];
            auto cte0 = vars[idx_.cte  + t - 1];
            auto eps0 = vars[idx_.epsi + t - 1];
            auto d0   = vars[idx_.delta + t - 1];
            auto a0   = vars[idx_.a     + t - 1];

            // 경로 예측값
            auto f0    = polyeval (coeffs_, x0);
            auto psid0 = CppAD::atan(polyderiv(coeffs_, x0));

            // 제약: 다음 상태 = 모델 예측값
            fg[1 + idx_.x    + t] = x1   - (x0 + v0 * CppAD::cos(psi0) * dt);
            fg[1 + idx_.y    + t] = y1   - (y0 + v0 * CppAD::sin(psi0) * dt);
            fg[1 + idx_.psi  + t] = psi1 - (psi0 + v0 * d0 / Lf * dt);
            fg[1 + idx_.v    + t] = v1   - (v0 + a0 * dt);
            fg[1 + idx_.cte  + t] = cte1 - ((f0 - y0) + v0 * CppAD::sin(eps0) * dt);
            fg[1 + idx_.epsi + t] = eps1 - ((psi0 - psid0) + v0 * d0 / Lf * dt);
        }
    }
};

// ─────────────────────────────────────────────
//  MPC 클래스 구현
// ─────────────────────────────────────────────
MPC::MPC(const MPCConfig& cfg) : cfg_(cfg) {}

MPCResult MPC::solve(const std::vector<double>& state,
                     const std::vector<double>& coeffs)
{
    using Dvec = CppAD::vector<double>;

    const size_t N = static_cast<size_t>(cfg_.N);
    VarIndex idx(N);

    // ── 변수 초기화 ────────────────────────────
    Dvec vars(idx.total_vars(), 0.0);
    vars[idx.x]   = state[0];
    vars[idx.y]   = state[1];
    vars[idx.psi] = state[2];
    vars[idx.v]   = state[3];
    vars[idx.cte] = state[4];
    vars[idx.epsi]= state[5];

    // ── 변수 상하한 ────────────────────────────
    Dvec vars_lb(idx.total_vars(),  1.0e19);
    Dvec vars_ub(idx.total_vars(), -1.0e19);

    for (size_t i = 0; i < idx.delta; ++i) {
        vars_lb[i] = -1.0e19;
        vars_ub[i] =  1.0e19;
    }
    // 조향각: ±25° (약 0.436 rad)
    for (size_t i = idx.delta; i < idx.a; ++i) {
        vars_lb[i] = -0.436;
        vars_ub[i] =  0.436;
    }
    // 가속도: [-1, 1]
    for (size_t i = idx.a; i < idx.total_vars(); ++i) {
        vars_lb[i] = -1.0;
        vars_ub[i] =  1.0;
    }

    // ── 제약 조건 상하한 ──────────────────────
    Dvec constr_lb(idx.total_constr(), 0.0);
    Dvec constr_ub(idx.total_constr(), 0.0);

    // 초기 상태는 고정
    for (int s = 0; s < 6; ++s) {
        constr_lb[s * N] = constr_ub[s * N] = state[s];
    }

    // ── Ipopt 옵션 ─────────────────────────────
    std::string options;
    options += "Integer print_level  0\n";
    options += "Sparse  true        forward\n";
    options += "Sparse  true        reverse\n";
    options += "Numeric max_cpu_time 0.05\n";

    // ── 솔버 실행 ──────────────────────────────
    CppAD::ipopt::solve_result<Dvec> solution;
    FGeval fg_eval(coeffs, cfg_);
    CppAD::ipopt::solve<Dvec, FGeval>(
        options, vars,
        vars_lb, vars_ub,
        constr_lb, constr_ub,
        fg_eval, solution);

    MPCResult result;
    if (solution.status == CppAD::ipopt::solve_result<Dvec>::success) {
        result.steering = solution.x[idx.delta];
        result.throttle = solution.x[idx.a];
        for (size_t t = 0; t < N; ++t) {
            result.mpc_x.push_back(solution.x[idx.x + t]);
            result.mpc_y.push_back(solution.x[idx.y + t]);
        }
    } else {
        std::cerr << "[MPC] Ipopt solve failed (status="
                  << solution.status << ")\n";
    }
    return result;
}
