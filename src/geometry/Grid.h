#pragma once

#include "geometry/GeometryTypes.h"

#include <vector>

namespace geometry {

/**
 * @brief Manages an NxN discrete logical grid and bidirectional canvas<->logical transforms.
 *
 * Logical coordinates place grid point (col, row) at exact integer coordinates
 * (static_cast<double>(col), static_cast<double>(row)) for col, row in [0, size - 1].
 * Canvas transforms preserve a 1:1 aspect ratio inside any window size so circles
 * remain geometrically circular regardless of window proportions.
 */
class Grid {
public:
    explicit Grid(int gridSize = constants::kDefaultGridSize);

    int size() const noexcept { return gridSize_; }

    void reset() noexcept;

    bool isValidIndex(int col, int row) const noexcept;
    bool isSelected(int col, int row) const noexcept;
    void setSelected(int col, int row, bool selected) noexcept;
    bool togglePoint(int col, int row) noexcept;

    std::size_t selectedCount() const noexcept;
    std::vector<Point2D> selectedPoints() const;
    std::vector<GridIndex> selectedIndices() const;

    /**
     * @brief Updates the canvas dimensions used to compute the square grid viewport.
     */
    void setViewportSize(int widthPixels, int heightPixels) noexcept;

    int viewportWidth() const noexcept { return viewportWidth_; }
    int viewportHeight() const noexcept { return viewportHeight_; }

    /**
     * @brief Pixel distance between adjacent logical grid points (always > 0).
     */
    double stepPixels() const noexcept { return stepPixels_; }

    /**
     * @brief Pixel radius of a rendered grid dot.
     */
    double pointRadiusPixels() const noexcept;

    /**
     * @brief Top-left pixel coordinates of logical (0, 0).
     */
    Point2D originPixels() const noexcept { return originPixels_; }

    /**
     * @brief Converts a continuous logical coordinate into canvas pixel coordinates.
     */
    Point2D logicalToCanvas(const Point2D& logical) const noexcept;

    /**
     * @brief Converts canvas pixel coordinates into continuous logical coordinates (never snapped).
     */
    Point2D canvasToLogical(double pixelX, double pixelY) const noexcept;

    /**
     * @brief Converts a scalar radius/length from logical units to canvas pixels.
     */
    double logicalLengthToPixels(double logicalLength) const noexcept;

    /**
     * @brief Converts a scalar radius/length from canvas pixels to logical units.
     */
    double pixelsToLogicalLength(double pixelLength) const noexcept;

    /**
     * @brief Finds a grid point within clickable hit radius of a canvas pixel position.
     * @return true if a grid point lies within the hit tolerance, false otherwise.
     */
    bool hitTestPoint(double pixelX, double pixelY, GridIndex& outIndex) const noexcept;

private:
    void recomputeTransform() noexcept;
    std::size_t flatIndex(int col, int row) const noexcept;

    int gridSize_ = constants::kDefaultGridSize;
    std::vector<bool> selected_;

    int viewportWidth_ = constants::kDefaultWindowWidth;
    int viewportHeight_ = constants::kDefaultWindowHeight;
    double stepPixels_ = 1.0;
    Point2D originPixels_{0.0, 0.0};
};

} // namespace geometry
