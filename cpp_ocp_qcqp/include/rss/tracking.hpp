#ifndef RSS_TRACKING_HPP
#define RSS_TRACKING_HPP

#include <cmath>
#include <stdexcept>

namespace rss {

// Task selection is independent of the HPIPM solver mode.
enum class TrackingMode { Position, Velocity };

inline constexpr double kDefaultVelocityCost[3][3]{{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};

// Velocity objectives accept symmetric positive-semidefinite task/control
// weights. No physical constraint tolerance is involved in this validation.
inline void validateVelocityWeight(const double (&weight)[3][3])
{
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            if (!std::isfinite(weight[i][j]) || weight[i][j] != weight[j][i])
                throw std::invalid_argument("velocity objective weights must be finite and symmetric");
        if (weight[i][i] < 0.)
            throw std::invalid_argument("velocity objective weights must be positive semidefinite");
    }
    const long double a = weight[0][0], b = weight[0][1], c = weight[0][2];
    const long double d = weight[1][1], e = weight[1][2], f = weight[2][2];
    if (a*d-b*b < 0.L || a*f-c*c < 0.L || d*f-e*e < 0.L ||
        a*(d*f-e*e)-b*(b*f-c*e)+c*(b*e-c*d) < 0.L)
        throw std::invalid_argument("velocity objective weights must be positive semidefinite");
}

} // namespace rss

#endif
