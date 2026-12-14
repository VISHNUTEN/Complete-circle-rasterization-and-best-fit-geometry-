#include "geometry/CircleRasterizer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace geometry {

namespace {
constexpr double kCellHalfExtent = 0.5;
constexpr double kBoundaryTolerance = 1e-9;
} // namespace

CircleRasterizer::CircleRasterizer(int gridSize)
    : gridSize_(gridSize) {
    if (gridSize_ < 2) {
        throw std::invalid_argument("CircleRasterizer grid size must be at least 2x2.");
    }
}

double CircleRasterizer::minDistanceToVoronoiCell(const Point2D& point,
                                                  int col,
                                                  int row) noexcept {
    const double cellMinX = static_cast<double>(col) - kCellHalfExtent;
    const double cellMaxX = static_cast<double>(col) + kCellHalfExtent;
    const double cellMinY = static_cast<double>(row) - kCellHalfExtent;
    const double cellMaxY = static_cast<double>(row) + kCellHalfExtent;

    const double closestX = std::clamp(point.x, cellMinX, cellMaxX);
    const double closestY = std::clamp(point.y, cellMinY, cellMaxY);
    return std::hypot(point.x - closestX, point.y - closestY);
}

double CircleRasterizer::maxDistanceToVoronoiCell(const Point2D& point,
                                                  int col,
                                                  int row) noexcept {
    const double cellMinX = static_cast<double>(col) - kCellHalfExtent;
    const double cellMaxX = static_cast<double>(col) + kCellHalfExtent;
    const double cellMinY = static_cast<double>(row) - kCellHalfExtent;
    const double cellMaxY = static_cast<double>(row) + kCellHalfExtent;

    const double maxDx = std::max(std::fabs(point.x - cellMinX), std::fabs(point.x - cellMaxX));
    const double maxDy = std::max(std::fabs(point.y - cellMinY), std::fabs(point.y - cellMaxY));
    return std::hypot(maxDx, maxDy);
}

RasterizationResult CircleRasterizer::rasterize(const Circle& circle) const {
    RasterizationResult result{};
    result.userCircle = circle;

    if (!std::isfinite(circle.center.x) || !std::isfinite(circle.center.y) ||
        !std::isfinite(circle.radius) || circle.radius < 0.0) {
        return result;
    }

    // Bounding box prune in logical grid coordinates: a cell at (col, row) can only
    // intersect the circle if its center is within R + half-diagonal (sqrt(2)/2) of center.
    const double cellReach = circle.radius + std::sqrt(2.0) * kCellHalfExtent + kBoundaryTolerance;
    const int minCol = std::max(0, static_cast<int>(std::floor(circle.center.x - cellReach)));
    const int maxCol =
        std::min(gridSize_ - 1, static_cast<int>(std::ceil(circle.center.x + cellReach)));
    const int minRow = std::max(0, static_cast<int>(std::floor(circle.center.y - cellReach)));
    const int maxRow =
        std::min(gridSize_ - 1, static_cast<int>(std::ceil(circle.center.y + cellReach)));

    if (minCol > maxCol || minRow > maxRow) {
        return result;
    }

    double minSelectedDist = std::numeric_limits<double>::infinity();
    double maxSelectedDist = 0.0;

    for (int row = minRow; row <= maxRow; ++row) {
        for (int col = minCol; col <= maxCol; ++col) {
            const double dMin = minDistanceToVoronoiCell(circle.center, col, row);
            const double dMax = maxDistanceToVoronoiCell(circle.center, col, row);

            if (circle.radius >= dMin - kBoundaryTolerance &&
                circle.radius <= dMax + kBoundaryTolerance) {
                result.selectedPoints.push_back(GridIndex{col, row});

                const double pointDist = circle.center.distanceTo(
                    Point2D{static_cast<double>(col), static_cast<double>(row)});
                minSelectedDist = std::min(minSelectedDist, pointDist);
                maxSelectedDist = std::max(maxSelectedDist, pointDist);
            }
        }
    }

    if (!result.selectedPoints.empty()) {
        result.hasSelectedPoints = true;
        result.innerRadius = minSelectedDist;
        result.outerRadius = maxSelectedDist;
    }

    return result;
}

void CircleRasterizer::applyToGrid(const RasterizationResult& result, Grid& grid) const {
    grid.reset();
    for (const GridIndex& idx : result.selectedPoints) {
        grid.setSelected(idx.col, idx.row, true);
    }
}

RasterizerSession::RasterizerSession(int gridSize)
    : grid_(gridSize), rasterizer_(gridSize) {}

void RasterizerSession::beginDrag(double pixelX, double pixelY) {
    grid_.reset();
    hasFinalResult_ = false;
    lastResult_ = RasterizationResult{};

    // Record exact continuous logical center without snapping to any grid point.
    activeCircle_.center = grid_.canvasToLogical(pixelX, pixelY);
    activeCircle_.radius = 0.0;
    isDragging_ = true;
}

void RasterizerSession::updateDrag(double pixelX, double pixelY) {
    if (!isDragging_) {
        return;
    }
    const Point2D currentLogical = grid_.canvasToLogical(pixelX, pixelY);
    activeCircle_.radius = activeCircle_.center.distanceTo(currentLogical);
}

void RasterizerSession::endDrag(double pixelX, double pixelY) {
    if (!isDragging_) {
        return;
    }
    const Point2D releaseLogical = grid_.canvasToLogical(pixelX, pixelY);
    activeCircle_.radius = activeCircle_.center.distanceTo(releaseLogical);
    isDragging_ = false;

    lastResult_ = rasterizer_.rasterize(activeCircle_);
    rasterizer_.applyToGrid(lastResult_, grid_);
    hasFinalResult_ = true;
}

void RasterizerSession::reset() {
    grid_.reset();
    isDragging_ = false;
    hasFinalResult_ = false;
    activeCircle_ = Circle{};
    lastResult_ = RasterizationResult{};
}

} // namespace geometry
