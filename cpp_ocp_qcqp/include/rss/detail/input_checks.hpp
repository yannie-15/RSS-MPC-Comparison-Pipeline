#ifndef RSS_DETAIL_INPUT_CHECKS_HPP
#define RSS_DETAIL_INPUT_CHECKS_HPP

#include <cmath>

namespace rss::detail {

// Velocity objectives accept symmetric positive-semidefinite task/control
// weights. No physical constraint tolerance is involved in this validation.
inline bool validVelocityWeight(const double (&weight)[3][3]) noexcept
{
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            if (!std::isfinite(weight[i][j]) || weight[i][j] != weight[j][i])
                return false;
        if (weight[i][i] < 0.) return false;
    }
    const long double a = weight[0][0], b = weight[0][1], c = weight[0][2];
    const long double d = weight[1][1], e = weight[1][2], f = weight[2][2];
    return a*d-b*b >= 0.L && a*f-c*c >= 0.L && d*f-e*e >= 0.L &&
           a*(d*f-e*e)-b*(b*f-c*e)+c*(b*e-c*d) >= 0.L;
}

template<class Config>
bool validTrackingConfig(const Config& config) noexcept
{
    using Mode = decltype(config.tracking_mode);
    if (config.tracking_mode == Mode::Position) return true;
    return config.tracking_mode == Mode::Velocity &&
           validVelocityWeight(config.Q_v) && validVelocityWeight(config.R) &&
           std::isfinite(config.proximal_weight) && config.proximal_weight >= 0.;
}

template<int MaxRounds, int Rows>
bool validStep(int rounds, const double (&pose)[3], const double (&reference)[Rows][3],
               const double (&velocity)[3]) noexcept
{
    if (rounds < 1 || rounds > MaxRounds) return false;
    for (int j = 0; j < 3; ++j)
        if (!std::isfinite(pose[j]) || !std::isfinite(velocity[j])) return false;
    for (const auto& row : reference)
        for (double value : row)
            if (!std::isfinite(value)) return false;
    return true;
}

}  // namespace rss::detail

#endif  // RSS_DETAIL_INPUT_CHECKS_HPP
