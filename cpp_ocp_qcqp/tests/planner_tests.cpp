#include "rss_mpc/planner.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::vector<rss_mpc::Pose2D> paperReference(int count) {
    constexpr std::array<std::array<double, 2>, 5> control{{
        {{0.0, 0.0}}, {{0.750, 0.250}}, {{0.250, 0.750}},
        {{1.250, -1.000}}, {{1.000, 0.0}},
    }};
    std::vector<rss_mpc::Pose2D> result(static_cast<std::size_t>(count));
    std::vector<double> cumulative(static_cast<std::size_t>(count), 0.0);
    for (int sample = 0; sample < count; ++sample) {
        const double t = static_cast<double>(sample) / static_cast<double>(count - 1);
        const double one_minus_t = 1.0 - t;
        const double basis[5] = {
            std::pow(one_minus_t, 4),
            4.0 * t * std::pow(one_minus_t, 3),
            6.0 * t * t * one_minus_t * one_minus_t,
            4.0 * t * t * t * one_minus_t,
            std::pow(t, 4),
        };
        for (int i = 0; i < 5; ++i) {
            result[static_cast<std::size_t>(sample)].x += basis[i] * control[i][0];
            result[static_cast<std::size_t>(sample)].y += basis[i] * control[i][1];
        }
        if (sample > 0) {
            const auto& current = result[static_cast<std::size_t>(sample)];
            const auto& previous = result[static_cast<std::size_t>(sample - 1)];
            cumulative[static_cast<std::size_t>(sample)] =
                cumulative[static_cast<std::size_t>(sample - 1)] +
                std::hypot(current.x - previous.x, current.y - previous.y);
        }
    }
    for (int sample = 0; sample < count; ++sample) {
        const double normalized = cumulative[static_cast<std::size_t>(sample)] / cumulative.back();
        result[static_cast<std::size_t>(sample)].psi =
            2.0 * std::acos(-1.0) * normalized * normalized;
    }
    return result;
}

void testStationaryReference() {
    const auto config = rss_mpc::PlannerConfig::paperDefaults();
    rss_mpc::PlannerInput input;
    input.current_pose_world = {0.0, 0.0, 0.0};
    input.current_velocity_body = {0.0, 0.0, 0.0};
    input.reference_pose_world.assign(static_cast<std::size_t>(config.horizon + 1),
                                      rss_mpc::Pose2D{});
    rss_mpc::RssOcpQcqpPlanner planner(config);
    const auto output = planner.solve(input);
    require(output.diagnostics.success, "stationary problem did not return a feasible solution");
    require(output.u_sequence.size() == static_cast<std::size_t>(config.horizon),
            "unexpected control horizon");
    for (const auto& u : output.u_sequence) {
        require(std::abs(u.x) < 1.0e-7 && std::abs(u.y) < 1.0e-7 && std::abs(u.z) < 1.0e-7,
                "stationary problem should return zero control");
    }
}

void testInputValidation() {
    const auto config = rss_mpc::PlannerConfig::paperDefaults();
    rss_mpc::RssOcpQcqpPlanner planner(config);
    rss_mpc::PlannerInput input;
    bool threw = false;
    try {
        (void)planner.solve(input);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    require(threw, "invalid reference horizon was not rejected");
}

void testPaperScenarioAgainstPythonGolden() {
    const auto config = rss_mpc::PlannerConfig::paperDefaults();
    const auto reference = paperReference(100);
    rss_mpc::PlannerInput input;
    input.current_pose_world = {0.05, 0.1, 0.2};
    input.current_velocity_body = {0.01, 0.01, 0.01};
    input.reference_pose_world.assign(reference.begin(),
                                      reference.begin() + config.horizon + 1);

    const std::array<rss_mpc::Vec3, 6> expected{{
        {0.0017894252, -0.0011393213, -0.0010331940},
        {0.0046715281, 0.0001845232, 0.0012737498},
        {0.0076875446, 0.0005021198, 0.0028912838},
        {0.0093669647, 0.0008185656, 0.0036967937},
        {0.0068099881, 0.0020152933, 0.0014922383},
        {-0.0053659171, -0.0015898421, -0.0021130716},
    }};

    rss_mpc::RssOcpQcqpPlanner planner(config);
    const auto output = planner.solve(input);
    require(output.diagnostics.success, "paper scenario did not return a feasible solution");
    require(output.u_sequence.size() == expected.size(), "paper scenario horizon mismatch");
    constexpr double tolerance = 2.0e-8;
    for (std::size_t i = 0; i < expected.size(); ++i) {
        const auto& actual = output.u_sequence[i];
        require(std::abs(actual.x - expected[i].x) <= tolerance &&
                    std::abs(actual.y - expected[i].y) <= tolerance &&
                    std::abs(actual.z - expected[i].z) <= tolerance,
                "C++ result differs from Python golden result");
    }
    for (const auto& iteration : output.diagnostics.iterations) {
        require(iteration.hpipm_status == 0 && iteration.accepted,
                "paper scenario HPIPM iteration was not accepted");
        require(iteration.convex_constraint_violation <= config.feasibility_tolerance &&
                    iteration.wheel_speed_violation <= config.feasibility_tolerance &&
                    iteration.steering_cone_violation <= config.feasibility_tolerance,
                "paper scenario violates a hard constraint");
    }
}

}  // namespace

int main() {
    try {
        testStationaryReference();
        testInputValidation();
        testPaperScenarioAgainstPythonGolden();
        std::cout << "all tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "test failure: " << error.what() << '\n';
        return 1;
    }
}
