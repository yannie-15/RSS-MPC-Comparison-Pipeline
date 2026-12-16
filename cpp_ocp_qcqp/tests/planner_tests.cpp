#include "rss/position_planner.hpp"
#include "rss/velocity_planner.hpp"

extern "C" {
#include <blasfeo_s_aux.h>
}

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <iostream>

namespace {

constexpr int K = RSS_CPP_PREDICTION_HORIZON;
constexpr int N = RSS_CPP_WHEEL_COUNT_VALUE;
#if RSS_CPP_WHEEL_COUNT_VALUE == 4
constexpr float kWheelPositionsM[N][2]{
    {0.3275F, 0.1675F},
    {-0.3275F, 0.1675F},
    {-0.3275F, -0.1675F},
    {0.3275F, -0.1675F},
};
#elif RSS_CPP_WHEEL_COUNT_VALUE == 3
constexpr float kWheelPositionsM[N][2]{
    {0.41F, 0.08F},
    {-0.19F, 0.31F},
    {-0.07F, -0.26F},
};
#elif RSS_CPP_WHEEL_COUNT_VALUE == 1
constexpr float kWheelPositionsM[N][2]{{0.0F, 0.0F}};
#else
#error "Add the test wheel layout for this wheel count."
#endif
std::int32_t g_test_status{};

rss::RobotConfig<N> testConfig()
{
    rss::RobotConfig<N> config{};
    for (int wheel = 0; wheel < N; ++wheel)
        std::copy_n(kWheelPositionsM[wheel], 2, config.wheel_positions_m[wheel]);
    config.control_period_s = 0.01F;
    config.Q[0][0] = 30.0F;
    config.Q[1][1] = 30.0F;
    config.Q[2][2] = 1.0F;
    config.R[0][0] = 0.3F;
    config.R[1][1] = 0.3F;
    config.R[2][2] = 0.3F;
    config.max_wheel_speed_mps = 5.0F;
    config.max_wheel_steering_rate_rad_per_s = 15.7079632679F;
    return config;
}

struct SteeringConstraintReference {
    float wheel_gram[3][3]{};
    float ell[2]{};
    float qq[3]{};
    float rq[3]{};
    float uq{};
};

void recordFailure(std::int32_t status)
{
    if (g_test_status == 0) {
        g_test_status = status;
    }
}

// A column crosses several packed matrix panels. The destination is contiguous.
// Reserve enough space even for an erroneous matrix stride on the vector side.
bool checkColumnExtraction()
{
    constexpr int rows = 13, columns = 9, capacity = 512, start = 3;
    constexpr float guard = -12345.0F;
    alignas(64) float packed[capacity]{}, values[capacity]{};
    if (blasfeo_memsize_smat(rows, columns) > sizeof(packed) ||
        blasfeo_memsize_svec(capacity) > sizeof(values)) return false;
    blasfeo_smat matrix{};
    blasfeo_svec output{};
    blasfeo_create_smat(rows, columns, &matrix, packed);
    blasfeo_create_svec(capacity, &output, values);
    if (matrix.cn <= 1 || start + rows * matrix.cn >= capacity) return false;
    for (int j = 0; j < columns; ++j)
        for (int i = 0; i < rows; ++i)
            blasfeo_sgein1(static_cast<float>(100 * j + i), &matrix, i, j);

    for (int column : {0, 5, 8}) {
        for (int first : {0, 1, 2, 3}) {
            for (int count : {3, 6, 9, 10}) {
                std::fill_n(output.pa, capacity, guard);
                blasfeo_scolex(count, &matrix, first, column, &output, start);
                for (int i = 0; i < capacity; ++i) {
                    const float expected = i >= start && i < start + count
                        ? static_cast<float>(100 * column + first + i - start) : guard;
                    if (output.pa[i] != expected) {
                        std::cerr << "scolex column " << column << " row " << first
                                  << " length " << count << " destination " << i << '\n';
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

void expectNearlyEqual(
    float actual,
    float expected,
    std::int32_t failure_status)
{
    const float scale =
        1.0F + std::fmax(std::fabs(actual), std::fabs(expected));
    if (!std::isfinite(actual) || !std::isfinite(expected) ||
        std::fabs(actual - expected) > 2.0e-5F * scale) {
        std::cerr << "Check " << failure_status << " actual " << actual
                  << " expected " << expected << '\n';
        recordFailure(failure_status);
    }
}

void calculateDenseReference(
    float wheel_x,
    float wheel_y,
    std::int32_t side,
    float steering_sine,
    float steering_cosine,
    const float (&anchor_velocity)[3],
    const float (&anchor_control)[3],
    SteeringConstraintReference& result)
{
    // This is the old pipeline expression, kept only as an independent test
    // oracle: M=H^T H, U=R_i H, T=(I+R_i)H.
    const float wheel_map[2][3]{
        {1.0F, 0.0F, -wheel_y},
        {0.0F, 1.0F, wheel_x},
    };
    const float side_sign = side == 0 ? 1.0F : -1.0F;
    const float rotation[2][2]{
        {steering_sine, -side_sign * steering_cosine},
        {side_sign * steering_cosine, steering_sine},
    };

    float steering_u[2][3]{};
    float steering_t[2][3]{};
    for (std::int32_t row = 0; row < 2; ++row) {
        for (std::int32_t column = 0; column < 3; ++column) {
            for (std::int32_t inner = 0; inner < 2; ++inner) {
                steering_u[row][column] +=
                    rotation[row][inner] * wheel_map[inner][column];
            }
            steering_t[row][column] =
                wheel_map[row][column] + steering_u[row][column];
        }
    }

    for (std::int32_t row = 0; row < 3; ++row) {
        for (std::int32_t column = 0; column < 3; ++column) {
            for (std::int32_t inner = 0; inner < 2; ++inner) {
                result.wheel_gram[row][column] +=
                    wheel_map[inner][row] * wheel_map[inner][column];
            }
        }
    }

    for (std::int32_t row = 0; row < 2; ++row) {
        for (std::int32_t component = 0; component < 3; ++component) {
            result.ell[row] +=
                steering_t[row][component] * anchor_velocity[component] +
                steering_u[row][component] * anchor_control[component];
        }
    }

    for (std::int32_t component = 0; component < 3; ++component) {
        for (std::int32_t row = 0; row < 2; ++row) {
            result.qq[component] -=
                steering_t[row][component] * result.ell[row];
            result.rq[component] -=
                steering_u[row][component] * result.ell[row];
        }
    }
    result.uq = -0.5F *
                (result.ell[0] * result.ell[0] +
                 result.ell[1] * result.ell[1]);
}

void calculateSparseExpansion(
    float wheel_x,
    float wheel_y,
    std::int32_t side,
    float steering_sine,
    float steering_cosine,
    const float (&anchor_velocity)[3],
    const float (&anchor_control)[3],
    SteeringConstraintReference& result)
{
    // Direct expansion of H=[1,0,-y; 0,1,x]. No H, T or U matrix is
    // materialized. This is the scalar form used by the embedded path.
    result.wheel_gram[0][0] = 1.0F;
    result.wheel_gram[0][2] = -wheel_y;
    result.wheel_gram[1][1] = 1.0F;
    result.wheel_gram[1][2] = wheel_x;
    result.wheel_gram[2][0] = -wheel_y;
    result.wheel_gram[2][1] = wheel_x;
    result.wheel_gram[2][2] =
        wheel_x * wheel_x + wheel_y * wheel_y;

    const float next_velocity[3]{
        anchor_velocity[0] + anchor_control[0],
        anchor_velocity[1] + anchor_control[1],
        anchor_velocity[2] + anchor_control[2],
    };
    const float current_wheel_velocity[2]{
        anchor_velocity[0] - wheel_y * anchor_velocity[2],
        anchor_velocity[1] + wheel_x * anchor_velocity[2],
    };
    const float next_wheel_velocity[2]{
        next_velocity[0] - wheel_y * next_velocity[2],
        next_velocity[1] + wheel_x * next_velocity[2],
    };

    const float side_sign = side == 0 ? 1.0F : -1.0F;
    result.ell[0] =
        current_wheel_velocity[0] +
        steering_sine * next_wheel_velocity[0] -
        side_sign * steering_cosine * next_wheel_velocity[1];
    result.ell[1] =
        current_wheel_velocity[1] +
        side_sign * steering_cosine * next_wheel_velocity[0] +
        steering_sine * next_wheel_velocity[1];

    // rotated_ell=R_i^T*ell. Therefore
    // rq=-(R_i H)^T ell=-H^T rotated_ell, and
    // qq=-((I+R_i)H)^T ell=-H^T(ell+rotated_ell).
    const float rotated_ell[2]{
        steering_sine * result.ell[0] +
            side_sign * steering_cosine * result.ell[1],
        -side_sign * steering_cosine * result.ell[0] +
            steering_sine * result.ell[1],
    };
    result.rq[0] = -rotated_ell[0];
    result.rq[1] = -rotated_ell[1];
    result.rq[2] =
        wheel_y * rotated_ell[0] - wheel_x * rotated_ell[1];

    const float combined_ell[2]{
        result.ell[0] + rotated_ell[0],
        result.ell[1] + rotated_ell[1],
    };
    result.qq[0] = -combined_ell[0];
    result.qq[1] = -combined_ell[1];
    result.qq[2] =
        wheel_y * combined_ell[0] - wheel_x * combined_ell[1];
    result.uq = -0.5F *
                (result.ell[0] * result.ell[0] +
                 result.ell[1] * result.ell[1]);
}

void sparseWheelPosition(
    std::int32_t wheel,
    float half_wheelbase,
    float half_track_width,
    float& wheel_x,
    float& wheel_y)
{
    // Pipeline order: (+x,+y), (-x,+y), (-x,-y), (+x,-y).
    const float x_sign[4]{1.0F, -1.0F, -1.0F, 1.0F};
    const float y_sign[4]{1.0F, 1.0F, -1.0F, -1.0F};
    wheel_x = x_sign[wheel] * half_wheelbase;
    wheel_y = y_sign[wheel] * half_track_width;
}

void compareConstraintResults(
    const SteeringConstraintReference& dense,
    const SteeringConstraintReference& sparse,
    std::int32_t status_base)
{
    for (std::int32_t row = 0; row < 3; ++row) {
        for (std::int32_t column = 0; column < 3; ++column) {
            expectNearlyEqual(
                sparse.wheel_gram[row][column],
                dense.wheel_gram[row][column],
                status_base + 1);
        }
    }
    for (std::int32_t row = 0; row < 2; ++row) {
        expectNearlyEqual(
            sparse.ell[row],
            dense.ell[row],
            status_base + 2);
    }
    for (std::int32_t component = 0; component < 3; ++component) {
        expectNearlyEqual(
            sparse.qq[component],
            dense.qq[component],
            status_base + 3);
        expectNearlyEqual(
            sparse.rq[component],
            dense.rq[component],
            status_base + 4);
    }
    expectNearlyEqual(
        sparse.uq,
        dense.uq,
        status_base + 5);
}

void runSparseExpansionEquivalenceTests()
{
    constexpr float kHalfWheelbase = 0.3275F;
    constexpr float kHalfTrackWidth = 0.1675F;
    constexpr float kSteeringStep = 0.157079632679F;
    const float steering_sine = std::sin(kSteeringStep);
    const float steering_cosine = std::cos(kSteeringStep);

    const float expected_wheel_position[4][2]{
        {kHalfWheelbase, kHalfTrackWidth},
        {-kHalfWheelbase, kHalfTrackWidth},
        {-kHalfWheelbase, -kHalfTrackWidth},
        {kHalfWheelbase, -kHalfTrackWidth},
    };
    const float anchor_velocity_samples[3][3]{
        {0.0F, 0.0F, 0.0F},
        {1.2F, -0.75F, 0.4F},
        {-4.5F, 3.25F, -2.2F},
    };
    const float anchor_control_samples[3][3]{
        {0.0F, 0.0F, 0.0F},
        {0.15F, -0.08F, -0.03F},
        {1.1F, -0.9F, 0.7F},
    };

    for (std::int32_t wheel = 0; wheel < 4; ++wheel) {
        float sparse_wheel_x{};
        float sparse_wheel_y{};
        sparseWheelPosition(
            wheel,
            kHalfWheelbase,
            kHalfTrackWidth,
            sparse_wheel_x,
            sparse_wheel_y);
        expectNearlyEqual(
            sparse_wheel_x,
            expected_wheel_position[wheel][0],
            200 + wheel);
        expectNearlyEqual(
            sparse_wheel_y,
            expected_wheel_position[wheel][1],
            200 + wheel);

        for (std::int32_t side = 0; side < 2; ++side) {
            for (std::int32_t sample = 0; sample < 3; ++sample) {
                SteeringConstraintReference dense{};
                SteeringConstraintReference sparse{};
                calculateDenseReference(
                    expected_wheel_position[wheel][0],
                    expected_wheel_position[wheel][1],
                    side,
                    steering_sine,
                    steering_cosine,
                    anchor_velocity_samples[sample],
                    anchor_control_samples[sample],
                    dense);
                calculateSparseExpansion(
                    sparse_wheel_x,
                    sparse_wheel_y,
                    side,
                    steering_sine,
                    steering_cosine,
                    anchor_velocity_samples[sample],
                    anchor_control_samples[sample],
                    sparse);
                compareConstraintResults(
                    dense,
                    sparse,
                    300 + wheel * 30 + side * 15 + sample * 5);
            }
        }
    }
}

// Evaluate the actual packed HPIPM rows at a nonzero RSS anchor. The oracle
// above forms the same inequalities directly in physical velocity and control.
void checkAnchorCoordinates(const s_ocp_qcqp& qp, const rss::RobotConfig<N>& config,
                            const float (&anchor)[K+1][3])
{
    const float angle = config.control_period_s * config.max_wheel_steering_rate_rad_per_s;
    const float limit2 = config.max_wheel_speed_mps * config.max_wheel_speed_mps;
    for (int k = 0; k <= K; ++k) {
        const int nu = qp.dim->nu[k], n = nu + qp.dim->nx[k];
        const int ng = qp.dim->ng[k], nq = qp.dim->nq[k];
        const float dv[3]{0.031F, -0.019F, 0.07F};
        const float du[3]{-0.017F, 0.058F, 0.03F};
        float z[9]{}, v[3]{}, u[3]{}, uhat[3]{};
        for (int j = 0; j < 3; ++j) {
            if (k > 0) z[n - 3 + j] = dv[j];
            v[j] = anchor[k][j] + (k > 0 ? dv[j] : 0.F);
            if (k < K) {
                z[j] = du[j];
                uhat[j] = anchor[k + 1][j] - anchor[k][j];
                u[j] = uhat[j] + du[j];
            }
        }
        for (int row = 0; row < nq; ++row) {
            // The HPIPM upper bound is stored with the opposite sign.
            float packed = qp.d[k].pa[2 * ng + nq + row];
            for (int i = 0; i < n; ++i) {
                packed += z[i] * BLASFEO_SMATEL(&qp.DCt[k], i, ng + row);
                for (int j = 0; j <= i; ++j)
                    packed += (i == j ? 0.5F : 1.F) * z[i] * z[j] *
                              BLASFEO_SMATEL(&qp.Hq[k][row], i, j);
            }
            if (k > 0 && row < N) {
                const auto& pos = config.wheel_positions_m[row];
                const float wx = v[0] - pos[1] * v[2], wy = v[1] + pos[0] * v[2];
                expectNearlyEqual(packed, (wx * wx + wy * wy - limit2) / limit2, 840);
                continue;
            }
            const int offset = row - (k > 0 ? N : 0);
            const auto& pos = config.wheel_positions_m[offset / 2];
            SteeringConstraintReference dense{};
            calculateDenseReference(pos[0], pos[1], offset % 2, std::sin(angle),
                                    std::cos(angle), anchor[k], uhat, dense);
            float physical = -dense.uq;
            for (int i = 0; i < 3; ++i) {
                physical += dense.qq[i] * v[i] + dense.rq[i] * u[i];
                for (int j = 0; j < 3; ++j)
                    physical += dense.wheel_gram[i][j] *
                        (v[i] * v[j] + u[i] * v[j] + 0.5F * u[i] * u[j]);
            }
            expectNearlyEqual(packed, physical, 841);
            if (k == 0) {
                const float ax = v[0] - pos[1] * v[2], ay = v[1] + pos[0] * v[2];
                const float bx = ax + u[0] - pos[1] * u[2], by = ay + u[1] + pos[0] * u[2];
                const float c = (offset % 2 == 0 ? 1.F : -1.F) * std::cos(angle);
                const float cone = c * (ax * by - ay * bx) - std::sin(angle) * (ax * bx + ay * by);
                float linear = qp.d[k].pa[ng + nq + offset];
                for (int j = 0; j < 3; ++j)
                    linear += du[j] * BLASFEO_SMATEL(&qp.DCt[k], j, offset);
                expectNearlyEqual(linear * (ax * ax + ay * ay), cone, 842);
            }
        }
    }
}

void runAnchorTests()
{
    const auto config = testConfig();
    const float pose[3]{}, reference[K + 1][3]{};
    float anchor[K + 1][3]{};
    for (int k = 0; k <= K; ++k) {
        anchor[k][0] = 0.7F + 0.014F * k;
        anchor[k][1] = -0.1F + 0.003F * k;
        anchor[k][2] = 0.13F - 0.005F * k;
    }
    auto check = [&](auto& backend) {
        float u[K][3];
        for (int k = 0; k < K; ++k)
            for (int j = 0; j < 3; ++j)
                u[k][j] = anchor[k + 1][j] - anchor[k][j];
        backend.solveConvexSubproblem(anchor[0], u);
        checkAnchorCoordinates(backend.qp_, config, anchor);
    };
    rss::detail::PositionBackend<K, N> position(config);
    position.prepareMpcStep(pose, reference);
    check(position);
    rss::detail::VelocityBackend<K, N> velocity(config);
    velocity.prepareMpcStep(reference);
    check(velocity);
}

struct TestPositionPlanner : rss::PositionPlanner<K, N> {
    using PositionPlanner::PositionPlanner;
    using PositionPlanner::backend_;
    using PositionPlanner::u_;
};

struct TestVelocityPlanner : rss::VelocityPlanner<K, N> {
    using VelocityPlanner::VelocityPlanner;
    using VelocityPlanner::backend_;
    using VelocityPlanner::u_;
};

void runStationaryProblem()
{
    const auto config = testConfig();
    TestPositionPlanner planner(config);
    const float pose[3]{2.5F, -1.25F, 0.8F};
    const float velocity[3]{};
    float reference[K + 1][3]{};
    for (auto& row : reference) std::copy_n(pose, 3, row);
    planner.calculate(pose, reference, velocity);
    const int status = planner.backend_.workspace_.status;
    std::cout << "Stationary P6 status " << status << '\n';
    if (status != SUCCESS) recordFailure(820);
    for (int j = 0; j < 3; ++j)
        expectNearlyEqual(planner.velocity()[j], 0.0F, 10 + K + j);
}

void runPlannerReuse()
{
    const auto config = testConfig();
    const float pose[3]{};
    const float moving[3]{0.5F, 0.0F, 0.0F};
    float reference[K + 1][3]{};
    auto check = [&](auto& planner, auto& fresh, int rounds) {
        planner.calculate(pose, reference, moving, rounds);
        fresh.calculate(pose, reference, moving, rounds);
        auto& backend = planner.backend_;
        const int status = backend.workspace_.status;
        const int nx = backend.qp_.dim->nx[1];
        std::cout << (nx == 6 ? "P6" : "V3") << " rounds " << rounds << " status " << status << '\n';
        if (K == 20 && rounds == 2 && status != SUCCESS) recordFailure(nx == 6 ? 829 : 830);
        if (status != fresh.backend_.workspace_.status) recordFailure(nx == 6 ? 821 : 825);
        const auto& anchor = backend.anchor_;
        for (int j = 0; j < 3; ++j) {
            expectNearlyEqual(planner.velocity()[j], moving[j] + planner.u_[0][j], 822);
            expectNearlyEqual(anchor[0][j], moving[j], 823);
        }
        float current[3]{moving[0], moving[1], moving[2]};
        for (int k = 0; k < K; ++k) {
            float state[6];
            s_ocp_qcqp_sol_get_x(k + 1, &backend.solution_, state);
            for (int j = 0; j < 3; ++j) {
                const float increment = planner.u_[k][j];
                if (!std::isfinite(increment) || increment != fresh.u_[k][j]) recordFailure(828);
                const float next = anchor[k+1][j] + state[nx-3+j];
                expectNearlyEqual(next, current[j] + increment, 824);
                current[j] = next;
            }
        }
    };
    TestPositionPlanner position(config);
    for (int k = 0; k <= K; ++k)
        reference[k][0] = 0.75F * config.control_period_s * k;
    for (int rounds : {3, 1, 2}) {
        TestPositionPlanner fresh(config);
        check(position, fresh, rounds);
    }
    TestVelocityPlanner velocity(config);
    for (auto& row : reference) row[0] = 0.75F;
    for (int rounds : {3, 1, 2}) {
        TestVelocityPlanner fresh(config);
        check(velocity, fresh, rounds);
    }
}

// With zero pose cost the minimizer holds the initial body velocity.
void runWheelLayout()
{
    auto config = testConfig();
    for (auto& row : config.Q) std::fill_n(row, 3, 0.0F);
    rss::PositionPlanner<K, N> planner(config);
    const float pose[3]{1.0F, -2.0F, 0.4F};
    const float velocity[3]{1.2F, -0.4F, 0.5F};
    const float minimum_velocity[3]{0.6F, -0.25F, 0.1F};
    const auto& initial = N == 1 ? minimum_velocity : velocity;
    float reference[K + 1][3]{};
    for (auto& row : reference) std::copy_n(pose, 3, row);
    planner.calculate(pose, reference, initial);
    std::cout << "Wheel layout N=" << N << " K=" << K << '\n';
    for (int j = 0; j < 3; ++j)
        expectNearlyEqual(planner.velocity()[j], initial[j], 710 + j);
}

}  // namespace

int main()
{
    // Do not invoke the solver if the underlying column operation is broken.
    if (!checkColumnExtraction()) return 1;
    runSparseExpansionEquivalenceTests();
    runAnchorTests();
    if (N == 4) {
        runStationaryProblem();
        runPlannerReuse();
    } else {
        runWheelLayout();
    }
    return g_test_status;
}
