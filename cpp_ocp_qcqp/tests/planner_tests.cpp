#include "rss/planner.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace {

constexpr std::int32_t kRectangularN = 4;
constexpr float kRectangularWheelPositionsM[kRectangularN][2]{
    {0.3275F, 0.1675F},
    {-0.3275F, 0.1675F},
    {-0.3275F, -0.1675F},
    {0.3275F, -0.1675F},
};
std::int32_t g_test_status{};

template<int N>
void setTestConfig(
    rss::RobotConfig<N>& config,
    const float (&wheel_positions_m)[N][2])
{
    for (std::int32_t wheel = 0; wheel < N; ++wheel) {
        config.wheel_positions_m[wheel][0] =
            wheel_positions_m[wheel][0];
        config.wheel_positions_m[wheel][1] =
            wheel_positions_m[wheel][1];
    }
    config.control_period_s = 0.01F;
    config.Q[0][0] = 30.0F;
    config.Q[1][1] = 30.0F;
    config.Q[2][2] = 1.0F;
    config.R[0][0] = 0.3F;
    config.R[1][1] = 0.3F;
    config.R[2][2] = 0.3F;
    config.max_wheel_speed_mps = 5.0F;
    config.max_wheel_steering_rate_rad_per_s = 15.7079632679F;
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

void expectNearlyEqual(
    double actual,
    double expected,
    std::int32_t failure_status)
{
    const double scale =
        1.0 + std::fmax(std::fabs(actual), std::fabs(expected));
    if (std::fabs(actual - expected) > 2.0e-5 * scale) {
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

}  // namespace

namespace {

template<int K>
void runStationaryProblem()
{
    rss::RobotConfig<kRectangularN> config{};
    setTestConfig(config, kRectangularWheelPositionsM);

    const std::size_t stage_count =
        static_cast<std::size_t>(K) + 1U;
    double reference_pose_world[K + 1][3]{};

    {
        rss::Planner<K, kRectangularN> planner(config);
        const auto& actual = planner.nativeSolverArguments();
        if (config.solver_mode != SPEED_ABS || actual.mode != SPEED_ABS ||
            actual.iter_max != 15 || actual.warm_start != 0) {
            recordFailure(800 + K);
        }
        double current_pose_world[3]{2.5, -1.25, 0.8};
        double current_body_velocity[3]{};
        for (std::size_t stage = 0U; stage < stage_count; ++stage) {
            reference_pose_world[stage][0] = current_pose_world[0];
            reference_pose_world[stage][1] = current_pose_world[1];
            reference_pose_world[stage][2] = current_pose_world[2];
        }
        planner.calculate(
            current_pose_world,
            reference_pose_world,
            current_body_velocity);

        // The public C++ default is two outer iterations. The third
        // ABI-compatible diagnostic slot must remain explicitly unused.
        if (planner.diagnostics()[2].status != -1 ||
            planner.diagnostics()[2].accepted) {
            recordFailure(8 + K);
        }

        const double* next_body_velocity = planner.velocity();
        for (std::int32_t component = 0; component < 3; ++component) {
            expectNearlyEqual(
                next_body_velocity[component],
                0.0F,
                10 + K + component);
        }
    }
}

void runPlannerReuse(rss::TrackingMode task, hpipm_mode mode)
{
    constexpr int K = 20;
    rss::RobotConfig<kRectangularN> config{};
    setTestConfig(config, kRectangularWheelPositionsM);
    config.tracking_mode = task;
    config.solver_mode = mode;
    rss::Planner<K, kRectangularN> planner(config);
    const double pose[3]{};
    const double moving[3]{0.5, 0., 0.};
    double reference[K + 1][3]{};
    for (int k = 0; k <= K; ++k)
        reference[k][0] = task == rss::TrackingMode::Position ? 0.75 * config.control_period_s * k : 0.75;
    static_assert(std::is_void_v<decltype(planner.calculate(pose, reference, moving))>);
    static_assert(std::is_member_function_pointer_v<decltype(&rss::Planner<K, kRectangularN>::calculate)>);

    const auto step = [&](const double (&velocity)[3], int rounds) {
        planner.calculate(pose, reference, velocity, rounds);
        for (int i = rounds; i < planner.maximumOuterIterations(); ++i) {
            const auto& d = planner.diagnostics()[i];
            if (d.status != -1 || d.iterations || d.accepted || d.solution_finite)
                recordFailure(821);
        }
        for (int j = 0; j < 3; ++j) {
            const double next = planner.velocity()[j];
            if (!std::isfinite(next) ||
                next != velocity[j] + planner.controlSequence()[0][j])
                recordFailure(822);
        }
    };
    const auto checkMoving = [&](int rounds) {
        step(moving, rounds);
        const auto& e = planner.executionDiagnostics();
        if (!planner.allIterationsSolved() || !e.usable ||
            e.outer != rounds || e.attempt != rounds - 1 || !planner.executionRawVelocityAvailable())
            recordFailure(823);
        for (int i = 0; i < rounds; ++i)
            if (planner.diagnostics()[i].status != SUCCESS || !planner.diagnostics()[i].accepted)
                recordFailure(824);
        const double* v = planner.velocity();
        for (const auto& wheel : config.wheel_positions_m) {
            const double x = v[0] - wheel[1] * v[2], y = v[1] + wheel[0] * v[2];
            const double rate = std::abs(std::atan2(y, x)) / config.control_period_s;
            if (std::hypot(x, y) > config.max_wheel_speed_mps * (1. + 1e-6) ||
                rate > config.max_wheel_steering_rate_rad_per_s * (1. + 1e-6))
                recordFailure(825);
        }
    };
    checkMoving(3);
    checkMoving(1);

    double first[K][3]{};
    for (int k = 0; k < K; ++k)
        std::copy_n(planner.controlSequence()[k], 3, first[k]);
    checkMoving(2);
    for (int k = 0; k < K; ++k)
        for (int j = 0; j < 3; ++j)
            if (planner.executionAnchor()[k][j] != first[k][j] ||
                planner.executionRawVelocity()[k+1][j] != planner.stateSequence()[k+1][3+j])
                recordFailure(827);
}

void runArbitraryWheelLayout()
{
    constexpr int kHorizon = 3;
    const float wheel_positions_m[3][2]{
        {0.41F, 0.08F},
        {-0.19F, 0.31F},
        {-0.07F, -0.26F},
    };
    rss::RobotConfig<3> config{};
    setTestConfig(config, wheel_positions_m);
    for (std::int32_t row = 0; row < 3; ++row) {
        for (std::int32_t column = 0; column < 3; ++column) {
            config.Q[row][column] = 0.0F;
        }
    }

    double reference_pose_world[kHorizon + 1][3]{};
    double current_pose_world[3]{1.0, -2.0, 0.4};
    double current_body_velocity[3]{1.2, -0.4, 0.5};
    for (std::int32_t stage = 0; stage <= kHorizon; ++stage) {
        reference_pose_world[stage][0] = current_pose_world[0];
        reference_pose_world[stage][1] = current_pose_world[1];
        reference_pose_world[stage][2] = current_pose_world[2];
    }

    rss::Planner<kHorizon, 3> planner(config);
    planner.calculate(
        current_pose_world,
        reference_pose_world,
        current_body_velocity);

    const double* next_body_velocity = planner.velocity();
    for (std::int32_t component = 0; component < 3; ++component) {
        expectNearlyEqual(
            next_body_velocity[component],
            current_body_velocity[component],
            710 + component);
    }
}

void runMinimumProblem()
{
    constexpr int kHorizon = 1;
    constexpr int kN = 1;
    const float wheel_positions_m[kN][2]{{0.0F, 0.0F}};
    rss::RobotConfig<kN> config{};
    setTestConfig(config, wheel_positions_m);
    for (std::int32_t row = 0; row < 3; ++row) {
        for (std::int32_t column = 0; column < 3; ++column) {
            config.Q[row][column] = 0.0F;
        }
    }

    rss::Planner<kHorizon, kN> planner(config);
    double current_pose_world[3]{};
    double reference_pose_world[kHorizon + 1][3]{};
    double current_body_velocity[3]{0.6, -0.25, 0.1};
    planner.calculate(
        current_pose_world,
        reference_pose_world,
        current_body_velocity);

    const double* next_body_velocity = planner.velocity();
    for (std::int32_t component = 0; component < 3; ++component) {
        expectNearlyEqual(
            next_body_velocity[component],
            current_body_velocity[component],
            730 + component);
    }
}

}  // namespace

int main()
{
    runSparseExpansionEquivalenceTests();

    // The caller owns K+1 world-reference rows for the whole calculate() call.
    // K=10 also verifies that there is no longer a fixed K<=6 capacity.
    runStationaryProblem<1>();
    runStationaryProblem<6>();
    runStationaryProblem<10>();
    for (auto mode : {SPEED_ABS, ROBUST}) {
        runPlannerReuse(rss::TrackingMode::Position, mode);
        runPlannerReuse(rss::TrackingMode::Velocity, mode);
    }
    runArbitraryWheelLayout();
    runMinimumProblem();
    return g_test_status;
}
