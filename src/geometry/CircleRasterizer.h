#pragma once

#include "geometry/GeometryTypes.h"
#include "geometry/Grid.h"

#include <vector>

namespace geometry {

/**
 * @brief Result of rasterizing a continuous circle onto a discrete grid.
 */
struct RasterizationResult {
    Circle userCircle{};
    std::vector<GridIndex> selectedPoints;
    double innerRadius = 0.0;
    double outerRadius = 0.0;
    bool hasSelectedPoints = false;
};

/**
 * @brief Selects the grid points that best represent a continuous circle using
 *        exact Voronoi-cell intersection.
 *
 * Each grid point (col, row) owns a unit square Voronoi cell:
 *   [col - 0.5, col + 0.5] x [row - 0.5, row + 0.5].
 *
 * For a circle centered at (cx, cy) with radius R >= 0, let d_min and d_max be
 * the minimum and maximum Euclidean distances from (cx, cy) to the closed square
 * cell. By continuity on the connected compact square, the circle circumference
 * intersects the Voronoi cell if and only if:
 *   d_min <= R <= d_max.
 */
class CircleRasterizer {
public:
    explicit CircleRasterizer(int gridSize = constants::kDefaultGridSize);

    int gridSize() const noexcept { return gridSize_; }

    /**
     * @brief Rasterizes a continuous circle (without snapping its center) onto the grid.
     */
    RasterizationResult rasterize(const Circle& circle) const;

    /**
     * @brief Applies a rasterization result to a Grid (resets previous selection first).
     */
    void applyToGrid(const RasterizationResult& result, Grid& grid) const;

    /**
     * @brief Minimum Euclidean distance from a point to the Voronoi cell of (col, row).
     */
    static double minDistanceToVoronoiCell(const Point2D& point, int col, int row) noexcept;

    /**
     * @brief Maximum Euclidean distance from a point to the Voronoi cell of (col, row).
     */
    static double maxDistanceToVoronoiCell(const Point2D& point, int col, int row) noexcept;

private:
    int gridSize_ = constants::kDefaultGridSize;
};

/**
 * @brief Pure-logic interaction controller for Problem 1 mouse-drag rasterization.
 *
 * Separates drag state transitions, preview calculation, finalization, and reset
 * behavior from the X11 windowing layer so the interaction workflow is unit-testable.
 */
class RasterizerSession {
public:
    explicit RasterizerSession(int gridSize = constants::kDefaultGridSize);

    const Grid& grid() const noexcept { return grid_; }
    Grid& grid() noexcept { return grid_; }

    bool isDragging() const noexcept { return isDragging_; }
    bool hasFinalResult() const noexcept { return hasFinalResult_; }

    const Circle& activeCircle() const noexcept { return activeCircle_; }
    const RasterizationResult& lastResult() const noexcept { return lastResult_; }

    void beginDrag(double pixelX, double pixelY);
    void updateDrag(double pixelX, double pixelY);
    void endDrag(double pixelX, double pixelY);
    void reset();

private:
    Grid grid_;
    CircleRasterizer rasterizer_;
    bool isDragging_ = false;
    bool hasFinalResult_ = false;
    Circle activeCircle_{};
    RasterizationResult lastResult_{};
};

} // namespace geometry
