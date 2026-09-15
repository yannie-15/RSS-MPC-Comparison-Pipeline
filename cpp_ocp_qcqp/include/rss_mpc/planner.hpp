#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace rss_mpc {

struct Vec2 {
    double x{0.0};
    double y{0.0};
};

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

struct Pose2D {
    double x{0.0};
    double y{0.0};
    double psi{0.0};
};

using Twist2D = Vec3;

struct WheelPosition {
    double dx{0.0};
    double dy{0.0};
};

struct PlannerConfig {
    int horizon{6};
    double dt{0.01};
    double max_wheel_speed{5.0};
    double max_steering_rate{15.707963267948966};
    double position_weight{30.0};
    double heading_weight{1.0};
    double control_weight{0.3};
    double rho{0.01};
    int outer_iterations{3};
    int hpipm_max_iterations{1000};
    double hpipm_tolerance{1.0e-8};
    double feasibility_tolerance{1.0e-8};
    std::vector<WheelPosition> wheels;

    static PlannerConfig paperDefaults();
};

struct PlannerInput {
    Pose2D current_pose_world;
    Twist2D current_velocity_body;
    // Exactly horizon+1 samples: reference at t0, ..., tK.
    std::vector<Pose2D> reference_pose_world;
};

struct IterationDiagnostics {
    int hpipm_status{-1};
    int hpipm_iterations{0};
    double solve_time_ms{0.0};
    double residual_stationarity{0.0};
    double residual_equality{0.0};
    double residual_inequality{0.0};
    double residual_complementarity{0.0};
    double convex_constraint_violation{0.0};
    double wheel_speed_violation{0.0};
    double steering_cone_violation{0.0};
    bool accepted{false};
};

struct PlannerDiagnostics {
    bool success{false};
    bool initial_anchor_feasible{false};
    std::string message;
    std::vector<IterationDiagnostics> iterations;
};

struct PlannerOutput {
    // Paper variable u^1, ..., u^K: body-velocity increments per sample.
    std::vector<Vec3> u_sequence;
    // nu^1, ..., nu^K in the chassis frame.
    std::vector<Twist2D> predicted_velocity_body;
    // z_n = H_n nu^1 for every wheel, as returned by Algorithm 1.
    std::vector<Vec2> first_wheel_velocity_body;
    PlannerDiagnostics diagnostics;
};

class RssOcpQcqpPlanner {
public:
    explicit RssOcpQcqpPlanner(PlannerConfig config = PlannerConfig::paperDefaults());
    ~RssOcpQcqpPlanner();

    RssOcpQcqpPlanner(const RssOcpQcqpPlanner&) = delete;
    RssOcpQcqpPlanner& operator=(const RssOcpQcqpPlanner&) = delete;
    RssOcpQcqpPlanner(RssOcpQcqpPlanner&&) noexcept;
    RssOcpQcqpPlanner& operator=(RssOcpQcqpPlanner&&) noexcept;

    PlannerOutput solve(const PlannerInput& input);
    const PlannerConfig& config() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace rss_mpc
