#pragma once

#include <vector>

namespace geometry::linalg {

/**
 * @brief Solves an N x N linear system A * x = b using Gaussian elimination
 *        with partial pivoting.
 *
 * @param a Coefficient matrix (N x N), passed by value for in-place elimination.
 * @param b Right-hand side vector (length N), passed by value.
 * @param outX Solution vector resized to N on success.
 * @param singularTol Relative pivot threshold below which the matrix is treated as singular.
 * @return true if a unique solution was found; false on dimension mismatch, non-finite
 *         inputs, or singular/ill-conditioned matrix.
 */
bool solveLinearSystem(std::vector<std::vector<double>> a,
                       std::vector<double> b,
                       std::vector<double>& outX,
                       double singularTol = 1e-12);

/**
 * @brief Computes all eigenvalues and orthonormal eigenvectors of a real symmetric N x N
 *        matrix using the cyclic Jacobi eigenvalue algorithm.
 *
 * Eigenvalues are returned in ascending order, and eigenvectors[row][col] holds the
 * component of eigenvector `col` at index `row`.
 *
 * @param matrix Real symmetric N x N matrix.
 * @param outEigenvalues Sorted eigenvalues (ascending, length N).
 * @param outEigenvectors Orthonormal eigenvector matrix (N x N, columns correspond to eigenvalues).
 * @param maxSweeps Maximum number of full Jacobi sweeps before failing.
 * @return true on convergence; false on invalid/non-finite inputs or non-convergence.
 */
bool jacobiEigenSymmetric(std::vector<std::vector<double>> matrix,
                          std::vector<double>& outEigenvalues,
                          std::vector<std::vector<double>>& outEigenvectors,
                          int maxSweeps = 100);

} // namespace geometry::linalg
