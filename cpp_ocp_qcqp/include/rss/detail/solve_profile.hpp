#ifndef RSS_PERF_SUPPORT_HPP
#define RSS_PERF_SUPPORT_HPP
#include <chrono>
#include <cmath>
#include <cstdint>
#include <array>
#include <vector>

// The fixed summary profile ABI is retained. Attempt trajectories use actual
// template dimensions and retain their allocated capacity between MPC calls.
struct RssPerfProfile {
    double prepare_s, model_update_s, solution_reset_s, solve_s;
    double result_extract_s, statistics_s;
    std::int32_t prepare_calls, outer_calls, solve_calls, inner_iterations;
    std::int32_t lq_factorizations, cholesky_factorizations;
    std::int32_t predictor_refinements, corrector_refinements;
    std::int32_t reserved[2];
    std::int32_t stat_columns, last_status;
};

namespace rss_perf {
using Clock = std::chrono::steady_clock;
inline thread_local RssPerfProfile profile{};
struct Attempt {
    std::int32_t outer, status, iterations, accepted;
    double solve_s;
    std::int32_t approximate_usable{};
    bool raw_recorded{}, raw_finite{};
    bool translation_recorded{};
    double translation_objective_offset{},translated_dynamics_bias_max{};
    std::uint64_t translation_before{},translation_after{};
    int horizon{}, wheel_count{};
    std::vector<int> translation_n;
    std::vector<std::array<double, 9>> translation_shift, translation_native_w;
    bool first_step_recorded{};
    int first_step_ng{};
    std::vector<std::array<double, 3>> first_step_D;
    std::vector<double> first_step_upper, first_step_mask;
    std::vector<std::array<double, 2>> first_step_wheel;
    std::vector<double> first_step_speed_squared;
    std::vector<std::array<double, 3>> raw_u, raw_anchor, raw_velocity;
    std::vector<std::array<double, 6>> raw_x;
    int solver_state_dimension{6};
    bool raw_velocity_recorded{}, pose_reconstructed{};

    void reset() noexcept {
        outer = status = iterations = accepted = approximate_usable = 0;
        solve_s = translation_objective_offset = translated_dynamics_bias_max = 0.;
        translation_before = translation_after = 0;
        raw_recorded = raw_finite = translation_recorded = first_step_recorded = false;
        raw_velocity_recorded = pose_reconstructed = false;
        first_step_ng = 0;
        solver_state_dimension = 6;
    }
    void prepare(int k, int wheels) {
        reset();
        horizon = k; wheel_count = wheels;
        translation_n.resize(k + 1);
        translation_shift.resize(k + 1); translation_native_w.resize(k + 1);
        raw_u.resize(k); raw_anchor.resize(k);
        raw_x.resize(k + 1); raw_velocity.resize(k + 1);
        first_step_D.resize(2 * wheels); first_step_upper.resize(2 * wheels);
        first_step_mask.resize(2 * wheels); first_step_wheel.resize(wheels);
        first_step_speed_squared.resize(wheels);
    }
};
inline thread_local Attempt attempts[6]{};
inline thread_local int attempt_count{};
inline void reset() {
    profile = RssPerfProfile{};
    attempt_count = 0;
    for (auto& item : attempts) item.reset();
}
inline double seconds(Clock::time_point begin, Clock::time_point end) {
    return std::chrono::duration<double>(end - begin).count();
}
struct ScopedTime {
    double& destination;
    Clock::time_point begin{Clock::now()};
    explicit ScopedTime(double& target) : destination(target) {}
    ~ScopedTime() {destination += seconds(begin, Clock::now());}
};
} // namespace rss_perf
#endif
