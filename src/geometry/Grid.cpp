#include "geometry/Grid.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace geometry {

Grid::Grid(int gridSize)
    : gridSize_(gridSize) {
    if (gridSize_ < 2) {
        throw std::invalid_argument("Grid size must be at least 2x2.");
    }
    selected_.assign(static_cast<std::size_t>(gridSize_ * gridSize_), false);
    recomputeTransform();
}

void Grid::reset() noexcept {
    std::fill(selected_.begin(), selected_.end(), false);
}

bool Grid::isValidIndex(int col, int row) const noexcept {
    return col >= 0 && col < gridSize_ && row >= 0 && row < gridSize_;
}

bool Grid::isSelected(int col, int row) const noexcept {
    if (!isValidIndex(col, row)) {
        return false;
    }
    return selected_[flatIndex(col, row)];
}

void Grid::setSelected(int col, int row, bool selected) noexcept {
    if (!isValidIndex(col, row)) {
        return;
    }
    selected_[flatIndex(col, row)] = selected;
}

bool Grid::togglePoint(int col, int row) noexcept {
    if (!isValidIndex(col, row)) {
        return false;
    }
    const std::size_t idx = flatIndex(col, row);
    selected_[idx] = !selected_[idx];
    return selected_[idx];
}

std::size_t Grid::selectedCount() const noexcept {
    return static_cast<std::size_t>(std::count(selected_.begin(), selected_.end(), true));
}

std::vector<Point2D> Grid::selectedPoints() const {
    std::vector<Point2D> points;
    for (int row = 0; row < gridSize_; ++row) {
        for (int col = 0; col < gridSize_; ++col) {
            if (isSelected(col, row)) {
                points.push_back(Point2D{static_cast<double>(col), static_cast<double>(row)});
            }
        }
    }
    return points;
}

std::vector<GridIndex> Grid::selectedIndices() const {
    std::vector<GridIndex> indices;
    for (int row = 0; row < gridSize_; ++row) {
        for (int col = 0; col < gridSize_; ++col) {
            if (isSelected(col, row)) {
                indices.push_back(GridIndex{col, row});
            }
        }
    }
    return indices;
}

void Grid::setViewportSize(int widthPixels, int heightPixels) noexcept {
    viewportWidth_ = std::max(1, widthPixels);
    viewportHeight_ = std::max(1, heightPixels);
    recomputeTransform();
}

double Grid::pointRadiusPixels() const noexcept {
    return std::max(2.0, stepPixels_ * constants::kPointRadiusFraction);
}

Point2D Grid::logicalToCanvas(const Point2D& logical) const noexcept {
    return Point2D{
        originPixels_.x + logical.x * stepPixels_,
        originPixels_.y + logical.y * stepPixels_
    };
}

Point2D Grid::canvasToLogical(double pixelX, double pixelY) const noexcept {
    return Point2D{
        (pixelX - originPixels_.x) / stepPixels_,
        (pixelY - originPixels_.y) / stepPixels_
    };
}

double Grid::logicalLengthToPixels(double logicalLength) const noexcept {
    return logicalLength * stepPixels_;
}

double Grid::pixelsToLogicalLength(double pixelLength) const noexcept {
    return pixelLength / stepPixels_;
}

bool Grid::hitTestPoint(double pixelX, double pixelY, GridIndex& outIndex) const noexcept {
    const Point2D logical = canvasToLogical(pixelX, pixelY);
    const int nearestCol = static_cast<int>(std::lround(logical.x));
    const int nearestRow = static_cast<int>(std::lround(logical.y));

    if (!isValidIndex(nearestCol, nearestRow)) {
        return false;
    }

    const Point2D snappedCanvas = logicalToCanvas(
        Point2D{static_cast<double>(nearestCol), static_cast<double>(nearestRow)}
    );
    const double dx = pixelX - snappedCanvas.x;
    const double dy = pixelY - snappedCanvas.y;
    const double hitRadiusPx = std::max(pointRadiusPixels() + 3.0,
                                        stepPixels_ * constants::kHitRadiusFraction);

    if (dx * dx + dy * dy <= hitRadiusPx * hitRadiusPx) {
        outIndex = GridIndex{nearestCol, nearestRow};
        return true;
    }
    return false;
}

void Grid::recomputeTransform() noexcept {
    const double availWidth = std::max(
        1.0, static_cast<double>(viewportWidth_) - 2.0 * constants::kSideMarginPixels);
    const double availHeight = std::max(
        1.0, static_cast<double>(viewportHeight_) - constants::kTopMarginPixels - constants::kBottomMarginPixels);

    const double gridSpanPixels = std::max(1.0, std::min(availWidth, availHeight));
    stepPixels_ = gridSpanPixels / static_cast<double>(gridSize_ - 1);

    originPixels_.x = (static_cast<double>(viewportWidth_) - gridSpanPixels) * 0.5;
    originPixels_.y = constants::kTopMarginPixels + (availHeight - gridSpanPixels) * 0.5;
}

std::size_t Grid::flatIndex(int col, int row) const noexcept {
    return static_cast<std::size_t>(row) * static_cast<std::size_t>(gridSize_) +
           static_cast<std::size_t>(col);
}

} // namespace geometry
