#include "geometry/LinearAlgebra.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

namespace geometry::linalg {

bool solveLinearSystem(std::vector<std::vector<double>> a,
                       std::vector<double> b,
                       std::vector<double>& outX,
                       double singularTol) {
    const std::size_t n = b.size();
    if (n == 0 || a.size() != n) {
        return false;
    }

    for (std::size_t row = 0; row < n; ++row) {
        if (a[row].size() != n || !std::isfinite(b[row])) {
            return false;
        }
        for (double val : a[row]) {
            if (!std::isfinite(val)) {
                return false;
            }
        }
    }

    // Compute row infinity norms for scale-aware singularity checking.
    std::vector<double> rowScale(n, 0.0);
    for (std::size_t row = 0; row < n; ++row) {
        double maxAbs = 0.0;
        for (double val : a[row]) {
            maxAbs = std::max(maxAbs, std::fabs(val));
        }
        if (maxAbs == 0.0) {
            return false;
        }
        rowScale[row] = maxAbs;
    }

    // Forward elimination with scaled partial pivoting.
    for (std::size_t col = 0; col < n; ++col) {
        std::size_t pivotRow = col;
        double bestRatio = 0.0;

        for (std::size_t row = col; row < n; ++row) {
            const double ratio = std::fabs(a[row][col]) / rowScale[row];
            if (ratio > bestRatio) {
                bestRatio = ratio;
                pivotRow = row;
            }
        }

        if (bestRatio <= singularTol || a[pivotRow][col] == 0.0) {
            return false;
        }

        if (pivotRow != col) {
            std::swap(a[pivotRow], a[col]);
            std::swap(b[pivotRow], b[col]);
            std::swap(rowScale[pivotRow], rowScale[col]);
        }

        const double pivot = a[col][col];
        for (std::size_t row = col + 1; row < n; ++row) {
            const double factor = a[row][col] / pivot;
            if (factor == 0.0) {
                continue;
            }
            a[row][col] = 0.0;
            for (std::size_t k = col + 1; k < n; ++k) {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }

    // Back-substitution.
    outX.assign(n, 0.0);
    for (std::size_t i = n; i-- > 0;) {
        double sum = b[i];
        for (std::size_t k = i + 1; k < n; ++k) {
            sum -= a[i][k] * outX[k];
        }
        if (std::fabs(a[i][i]) <= singularTol * rowScale[i]) {
            return false;
        }
        outX[i] = sum / a[i][i];
        if (!std::isfinite(outX[i])) {
            return false;
        }
    }

    return true;
}

bool jacobiEigenSymmetric(std::vector<std::vector<double>> matrix,
                          std::vector<double>& outEigenvalues,
                          std::vector<std::vector<double>>& outEigenvectors,
                          int maxSweeps) {
    const std::size_t n = matrix.size();
    if (n == 0 || maxSweeps <= 0) {
        return false;
    }

    for (std::size_t r = 0; r < n; ++r) {
        if (matrix[r].size() != n) {
            return false;
        }
        for (double val : matrix[r]) {
            if (!std::isfinite(val)) {
                return false;
            }
        }
    }

    // Enforce exact symmetry and compute Frobenius scale for convergence tolerance.
    double frobeniusSq = 0.0;
    for (std::size_t r = 0; r < n; ++r) {
        frobeniusSq += matrix[r][r] * matrix[r][r];
        for (std::size_t c = r + 1; c < n; ++c) {
            const double sym = 0.5 * (matrix[r][c] + matrix[c][r]);
            matrix[r][c] = sym;
            matrix[c][r] = sym;
            frobeniusSq += 2.0 * sym * sym;
        }
    }

    std::vector<std::vector<double>> v(n, std::vector<double>(n, 0.0));
    for (std::size_t i = 0; i < n; ++i) {
        v[i][i] = 1.0;
    }

    const double scale = std::sqrt(frobeniusSq);
    const double offDiagTol = std::max(1e-15, 1e-15 * scale);

    bool converged = (n == 1);
    for (int sweep = 0; sweep < maxSweeps && !converged; ++sweep) {
        double maxOffDiag = 0.0;
        for (std::size_t p = 0; p < n; ++p) {
            for (std::size_t q = p + 1; q < n; ++q) {
                maxOffDiag = std::max(maxOffDiag, std::fabs(matrix[p][q]));
            }
        }

        if (maxOffDiag <= offDiagTol) {
            converged = true;
            break;
        }

        for (std::size_t p = 0; p < n; ++p) {
            for (std::size_t q = p + 1; q < n; ++q) {
                const double apq = matrix[p][q];
                if (std::fabs(apq) <= offDiagTol) {
                    continue;
                }

                const double tau = (matrix[q][q] - matrix[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0)
                                     ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                     : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;

                const double app = matrix[p][p];
                const double aqq = matrix[q][q];
                matrix[p][p] = app - t * apq;
                matrix[q][q] = aqq + t * apq;
                matrix[p][q] = 0.0;
                matrix[q][p] = 0.0;

                for (std::size_t r = 0; r < n; ++r) {
                    if (r == p || r == q) {
                        continue;
                    }
                    const double arp = matrix[r][p];
                    const double arq = matrix[r][q];
                    matrix[r][p] = c * arp - s * arq;
                    matrix[p][r] = matrix[r][p];
                    matrix[r][q] = s * arp + c * arq;
                    matrix[q][r] = matrix[r][q];
                }

                for (std::size_t r = 0; r < n; ++r) {
                    const double vrp = v[r][p];
                    const double vrq = v[r][q];
                    v[r][p] = c * vrp - s * vrq;
                    v[r][q] = s * vrp + c * vrq;
                }
            }
        }
    }

    if (!converged) {
        double maxOffDiag = 0.0;
        for (std::size_t p = 0; p < n; ++p) {
            for (std::size_t q = p + 1; q < n; ++q) {
                maxOffDiag = std::max(maxOffDiag, std::fabs(matrix[p][q]));
            }
        }
        if (maxOffDiag > 1e-12 * std::max(1.0, scale)) {
            return false;
        }
    }

    // Sort eigenvalues and corresponding eigenvector columns in ascending order.
    std::vector<std::size_t> order(n);
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::sort(order.begin(), order.end(), [&](std::size_t lhs, std::size_t rhs) {
        return matrix[lhs][lhs] < matrix[rhs][rhs];
    });

    outEigenvalues.resize(n);
    outEigenvectors.assign(n, std::vector<double>(n, 0.0));
    for (std::size_t col = 0; col < n; ++col) {
        const std::size_t src = order[col];
        outEigenvalues[col] = matrix[src][src];
        for (std::size_t row = 0; row < n; ++row) {
            outEigenvectors[row][col] = v[row][src];
        }
    }

    return true;
}

} // namespace geometry::linalg
