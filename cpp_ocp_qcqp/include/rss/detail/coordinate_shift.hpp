#ifndef RSS_DETAIL_COORDINATE_SHIFT_HPP
#define RSS_DETAIL_COORDINATE_SHIFT_HPP

#include <algorithm>

#include "rss/detail/translation_trace.hpp"

extern "C" {
#include <hpipm_d_ocp_qcqp.h>
#include <hpipm_d_ocp_qcqp_sol.h>
}

namespace rss::detail {

// Z changes variables from z to w = z - shift. The shift follows the
// zero-increment rollout. It changes neither the feasible set nor IPM settings.
template<int K, int N, int NX>
class CoordinateShift {
public:
    double apply(const d_ocp_qcqp_dim& dim, d_ocp_qcqp& problem,
                 const double (&rollout)[K + 1][6], int outer)
    {
        double objective_offset = 0.;
        for (int s = 0; s <= K; ++s)
            std::copy_n(rollout[s] + (6 - NX), NX, shifts_[s] + dim.nu[s]);

        for (int s = 0; s <= K; ++s) {
            const int n = dim.nu[s] + dim.nx[s];
            const int nb = dim.nb[s], ng = dim.ng[s], nq = dim.nq[s];
            const int count = nb + ng + nq;
            const double* shift = shifts_[s];
            double* bounds = problem.d[s].pa;
            std::copy_n(problem.rqz[s].pa, n, saved_g_[s]);
            std::copy_n(bounds, 2 * count, saved_d_[s]);

            // 1/2 z'H z + g'z gives gradient g + H*shift in shifted coordinates.
            for (int j = 0; j < n; ++j) {
                const double delta = rowProduct(problem.RSQrq[s], j, shift, n);
                problem.rqz[s].pa[j] = saved_g_[s][j] + delta;
                objective_offset += shift[j] * (saved_g_[s][j] + 0.5 * delta);
            }
            for (int c = 0; c < nq; ++c) {
                double offset = 0.;
                for (int j = 0; j < n; ++j) {
                    const double g = BLASFEO_DMATEL(problem.DCt + s, j, ng + c);
                    saved_linear_[s][c][j] = g;
                    const double delta = rowProduct(problem.Hq[s][c], j, shift, n);
                    BLASFEO_DMATEL(problem.DCt + s, j, ng + c) = g + delta;
                    offset += shift[j] * (g + 0.5 * delta);
                }
                bounds[nb + ng + c] -= offset;
                bounds[count + nb + ng + c] += offset;
            }
            for (int c = 0; c < ng; ++c) {
                double offset = 0.;
                for (int j = 0; j < n; ++j)
                    offset += BLASFEO_DMATEL(problem.DCt + s, j, c) * shift[j];
                bounds[nb + c] -= offset;
                bounds[count + nb + c] += offset;
            }
            // The indices of the box constraints refer to [u;x].
            for (int j = 0; j < nb; ++j) {
                const double offset = shift[problem.idxb[s][j]];
                bounds[j] -= offset;
                bounds[count + j] += offset;
            }
            if (s == K) continue;
            for (int j = 0; j < NX; ++j) {
                double translated = saved_b_[s][j] = problem.b[s].pa[j];
                for (int k = 0; k < n; ++k)
                    translated += BLASFEO_DMATEL(problem.BAbt + s, k, j) * shift[k];
                problem.b[s].pa[j] = translated - shifts_[s + 1][dim.nu[s + 1] + j];
            }
        }
        writeTranslationTrace<K, N, NX>(outer, dim, problem, objective_offset,
            shifts_, saved_g_, saved_d_, saved_linear_, saved_b_);
        return objective_offset;
    }

    // Restore the saved coefficients exactly, then return the solution in z.
    void restore(const d_ocp_qcqp_dim& dim, d_ocp_qcqp& problem,
                 d_ocp_qcqp_sol& solution) const
    {
        for (int s = 0; s <= K; ++s) {
            const int n = dim.nu[s] + dim.nx[s];
            const int ng = dim.ng[s], nq = dim.nq[s];
            std::copy_n(saved_g_[s], n, problem.rqz[s].pa);
            std::copy_n(saved_d_[s], 2 * (dim.nb[s] + ng + nq), problem.d[s].pa);
            for (int c = 0; c < nq; ++c)
                for (int j = 0; j < n; ++j)
                    BLASFEO_DMATEL(problem.DCt + s, j, ng + c) = saved_linear_[s][c][j];
            if (s < K) std::copy_n(saved_b_[s], NX, problem.b[s].pa);
            for (int j = 0; j < n; ++j) solution.ux[s].pa[j] += shifts_[s][j];
        }
    }

private:
    static double rowProduct(const blasfeo_dmat& h, int row, const double* v, int n)
    {
        double result = 0.;
        for (int k = 0; k < n; ++k)
            result += BLASFEO_DMATEL(&h, std::max(row, k), std::min(row, k)) * v[k];
        return result;
    }

    double shifts_[K + 1][NX + 3]{};
    double saved_g_[K + 1][NX + 3]{};
    double saved_linear_[K + 1][3 * N][NX + 3]{};
    double saved_d_[K + 1][2 * (NX + 4 * N)]{};
    double saved_b_[K][NX]{};
};

}  // namespace rss::detail

#endif  // RSS_DETAIL_COORDINATE_SHIFT_HPP
