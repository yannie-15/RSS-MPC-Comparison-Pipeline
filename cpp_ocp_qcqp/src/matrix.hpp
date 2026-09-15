#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace rss_mpc::detail {

// HPIPM setters consume column-major matrices. Keeping this representation at
// the model boundary avoids an implicit transpose at every solve.
class Matrix {
public:
    Matrix() = default;
    Matrix(int rows, int cols, double value = 0.0)
        : rows_(rows), cols_(cols), data_(static_cast<std::size_t>(rows * cols), value) {
        if (rows < 0 || cols < 0) {
            throw std::invalid_argument("negative matrix dimension");
        }
    }

    int rows() const noexcept { return rows_; }
    int cols() const noexcept { return cols_; }
    double* data() noexcept { return data_.data(); }
    const double* data() const noexcept { return data_.data(); }

    double& operator()(int row, int col) {
        return data_.at(static_cast<std::size_t>(row + rows_ * col));
    }
    double operator()(int row, int col) const {
        return data_.at(static_cast<std::size_t>(row + rows_ * col));
    }

    void fill(double value) { std::fill(data_.begin(), data_.end(), value); }

private:
    int rows_{0};
    int cols_{0};
    std::vector<double> data_;
};

inline double dot(const std::vector<double>& a, const std::vector<double>& b) {
    if (a.size() != b.size()) {
        throw std::invalid_argument("dot product dimension mismatch");
    }
    double result = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        result += a[i] * b[i];
    }
    return result;
}

inline std::vector<double> matVec(const Matrix& a, const std::vector<double>& x) {
    if (a.cols() != static_cast<int>(x.size())) {
        throw std::invalid_argument("matrix-vector dimension mismatch");
    }
    std::vector<double> y(static_cast<std::size_t>(a.rows()), 0.0);
    for (int col = 0; col < a.cols(); ++col) {
        for (int row = 0; row < a.rows(); ++row) {
            y[static_cast<std::size_t>(row)] += a(row, col) * x[static_cast<std::size_t>(col)];
        }
    }
    return y;
}

inline double quadratic(const Matrix& h, const std::vector<double>& x) {
    return dot(x, matVec(h, x));
}

inline bool allFinite(const std::vector<double>& values) {
    return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

}  // namespace rss_mpc::detail

