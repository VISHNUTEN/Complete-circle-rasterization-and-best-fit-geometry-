#pragma once

#include "geometry/GeometryTypes.h"
#include "geometry/Grid.h"

#include <cstddef>
#include <string>
#include <vector>

namespace geometry {

/**
 * @brief Result of algebraic least-squares circle fitting: x^2 + y^2 + Ax + By + C = 0.
 */
struct CircleFitResult {
    FitStatus status = FitStatus::InsufficientPoints;
    Circle circle{};
    double coeffA = 0.0;
    double coeffB = 0.0;
    double coeffC = 0.0;
    double rmsRadialError = 0.0;
    std::size_t pointCount = 0;

    bool ok() const noexcept { return status == FitStatus::Success; }
};

/**
 * @brief Fits a circle to 2D points via centered algebraic least squares.
 *
 * Minimizes sum_i (u_i^2 + v_i^2 + A' u_i + B' v_i + C')^2 in centroid-shifted
 * coordinates u_i = x_i - x_bar, v_i = y_i - y_bar, solving the 3x3 normal
 * equations using Gaussian elimination with scaled partial pivoting.
 */
class CircleFitter {
public:
    static CircleFitResult fit(const std::vector<Point2D>& points);
};

/**
 * @brief Pure-logic session controller for Problem 2 (Best-Fit Circle).
 *
 * Encapsulates grid toggling, 'G' best-fit circle generation, 'C' reset, and
 * human-readable status/error reporting independently of X11.
 */
class CircleFitterSession {
public:
    explicit CircleFitterSession(int gridSize = constants::kDefaultGridSize);

    const Grid& grid() const noexcept { return grid_; }
    Grid& grid() noexcept { return grid_; }

    bool hasFittedCircle() const noexcept { return hasFittedCircle_; }
    const CircleFitResult& lastFitResult() const noexcept { return lastResult_; }
    const std::string& statusMessage() const noexcept { return statusMessage_; }
    bool statusIsError() const noexcept { return statusIsError_; }

    bool toggleAtPixel(double pixelX, double pixelY);
    bool generateBestFitCircle();
    void reset();

private:
    Grid grid_;
    bool hasFittedCircle_ = false;
    CircleFitResult lastResult_{};
    std::string statusMessage_;
    bool statusIsError_ = false;
};

} // namespace geometry
