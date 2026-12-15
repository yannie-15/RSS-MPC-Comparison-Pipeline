#ifndef RSS_DETAIL_TRANSLATION_TRACE_HPP
#define RSS_DETAIL_TRANSLATION_TRACE_HPP

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>

extern "C" {
#include <hpipm_d_ocp_qcqp.h>
}

namespace rss::detail {

// Optional matrix audit. Each JSON line describes one stage before the solve.
template<int K, int N, int NX>
void writeTranslationTrace(
    int outer_index,
    const d_ocp_qcqp_dim& dim,
    const d_ocp_qcqp& problem,
    double objective_offset,
    const double (&shifts)[K + 1][NX + 3],
    const double (&saved_g)[K + 1][NX + 3],
    const double (&saved_d)[K + 1][2 * (NX + 4 * N)],
    const double (&saved_linear)[K + 1][3 * N][NX + 3],
    const double (&saved_b)[K][NX])
{
    const char* path = std::getenv("RSS_TRANSLATION_COEFFICIENT_TRACE_PATH");
    if (!path || !*path) return;
    std::ofstream trace(path, std::ios::app);
    if (!trace) return;
    trace << std::setprecision(17);

    const auto writeVector = [&](const char* name, const double* values, int count) {
        trace << ",\"" << name << "\":[";
        for (int j = 0; j < count; ++j) {
            if (j) trace << ',';
            if (std::isfinite(values[j])) trace << values[j];
            else trace << "null";
        }
        trace << ']';
    };

    // HPIPM stores the lower triangle. The audit expects a full row-major matrix.
    constexpr int max_variables = NX + 3;
    const auto writeHessian = [&](const char* name, const blasfeo_dmat* matrix, int n) {
        double entries[max_variables * max_variables];
        for (int j = 0; j < n; ++j)
            for (int k = 0; k < n; ++k)
                entries[j * n + k] = BLASFEO_DMATEL(matrix, std::max(j, k), std::min(j, k));
        writeVector(name, entries, n * n);
    };

    for (int stage = 0; stage <= K; ++stage) {
        const int nu = dim.nu[stage];
        const int n = nu + dim.nx[stage];
        const int nb = dim.nb[stage];
        const int ng = dim.ng[stage];
        const int nq = dim.nq[stage];
        const int nc = 2 * (nb + ng + nq);
        trace << "{\"outer\":" << outer_index << ",\"stage\":" << stage
              << ",\"n\":" << n << ",\"nu\":" << nu << ",\"nb\":" << nb
              << ",\"ng\":" << ng << ",\"nq\":" << nq
              << ",\"objective_constant_offset_all_stages\":" << objective_offset;
        writeVector("shift", shifts[stage], n);
        writeVector("g_original", saved_g[stage], n);
        writeVector("g_transformed", problem.rqz[stage].pa, n);
        writeVector("d_original", saved_d[stage], nc);
        writeVector("d_transformed", problem.d[stage].pa, nc);
        writeHessian("H", problem.RSQrq + stage, n);

        trace << ",\"idxb\":[";
        for (int j = 0; j < nb; ++j) {
            if (j) trace << ',';
            trace << problem.idxb[stage][j];
        }
        trace << "],\"general_rows\":[";
        double linear[max_variables];
        for (int c = 0; c < ng; ++c) {
            if (c) trace << ',';
            trace << "{\"row\":" << c;
            for (int j = 0; j < n; ++j)
                linear[j] = BLASFEO_DMATEL(problem.DCt + stage, j, c);
            writeVector("linear", linear, n);
            trace << '}';
        }
        trace << "],\"quadratic_rows\":[";
        for (int c = 0; c < nq; ++c) {
            if (c) trace << ',';
            trace << "{\"row\":" << c;
            writeHessian("Hq", &problem.Hq[stage][c], n);
            writeVector("gq_original", saved_linear[stage][c], n);
            for (int j = 0; j < n; ++j)
                linear[j] = BLASFEO_DMATEL(problem.DCt + stage, j, ng + c);
            writeVector("gq_transformed", linear, n);
            trace << '}';
        }
        trace << ']';

        if (stage < K) {
            writeVector("b_original", saved_b[stage], NX);
            writeVector("b_transformed", problem.b[stage].pa, NX);
            writeVector("next_state_shift", shifts[stage + 1] + dim.nu[stage + 1], NX);
            double slope[max_variables * NX];
            for (int j = 0; j < n; ++j)
                for (int k = 0; k < NX; ++k)
                    slope[j * NX + k] = BLASFEO_DMATEL(problem.BAbt + stage, j, k);
            writeVector("BAbt_slope", slope, n * NX);
        }
        trace << "}\n";
    }
}

}  // namespace rss::detail

#endif  // RSS_DETAIL_TRANSLATION_TRACE_HPP
