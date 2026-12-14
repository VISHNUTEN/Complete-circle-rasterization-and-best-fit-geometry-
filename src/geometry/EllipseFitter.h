#pragma once

#include "geometry/GeometryTypes.h"

#include <cstddef>
#include <vector>

namespace geometry {

/**
 * @brief Result of constrained least-squares ellipse fitting.
 *
 * Represents a valid rotated ellipse:
 *   center, semiMajor >= semiMinor > 0, angleRad in (-pi/2, pi/2],
 * along with the canonical general conic coefficients:
 *   A*x^2 + B*x*y + C*y^2 + D*x + E*y + F = 0  (satisfying B^2 - 4AC < 0)
 * in centered coordinates (around the fitted ellipse center or data centroid)
 * and the RMS first-order geometric (Sampson) distance error.
 */
struct EllipseFitResult {
    FitStatus status = FitStatus::InsufficientPoints;
    Ellipse ellipse{};
    double rmsError = 0.0;
    std::size_t pointCount = 0;

    bool ok() const noexcept { return status == FitStatus::Success; }
};

/**
 * @brief Fits an ellipse to 2D points via PCA-whitened Halir-Flusser direct least squares.
 *
 * Enforces the exact ellipse constraint 4*A*C - B^2 = 1 so the fitted conic is
 * guaranteed to be an ellipse (never a hyperbola or parabola), while handling
 * exact (zero-noise) ellipses, rotated ellipses, translated/scaled coordinates,
 * and degenerate configurations safely.
 */
class EllipseFitter {
public:
    static EllipseFitResult fit(const std::vector<Point2D>& points);
};

} // namespace geometry
