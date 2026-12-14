#pragma once

#include <cmath>
#include <cstdint>

namespace geometry {

namespace constants {
constexpr int kDefaultGridSize = 20;
constexpr int kDefaultWindowWidth = 720;
constexpr int kDefaultWindowHeight = 760;
constexpr double kSideMarginPixels = 48.0;
constexpr double kTopMarginPixels = 48.0;
constexpr double kBottomMarginPixels = 52.0;
constexpr double kPointRadiusFraction = 0.22;
constexpr double kHitRadiusFraction = 0.42;
constexpr double kEpsilon = 1e-9;
} // namespace constants

/**
 * @brief 2D point in continuous coordinates (either logical grid space or canvas pixel space).
 */
struct Point2D {
    double x = 0.0;
    double y = 0.0;

    double squaredDistanceTo(const Point2D& other) const noexcept {
        const double dx = x - other.x;
        const double dy = y - other.y;
        return dx * dx + dy * dy;
    }

    double distanceTo(const Point2D& other) const noexcept {
        return std::sqrt(squaredDistanceTo(other));
    }
};

/**
 * @brief Integer coordinates indexing a point in the discrete NxN grid.
 */
struct GridIndex {
    int col = 0;
    int row = 0;

    bool operator==(const GridIndex& other) const noexcept {
        return col == other.col && row == other.row;
    }

    bool operator!=(const GridIndex& other) const noexcept {
        return !(*this == other);
    }
};

/**
 * @brief Circle parameterized by center and radius in logical space.
 */
struct Circle {
    Point2D center{};
    double radius = 0.0;
};

/**
 * @brief Ellipse parameterized by center, semi-axes, and counter-clockwise orientation angle (radians).
 */
struct Ellipse {
    Point2D center{};
    double semiMajor = 0.0;
    double semiMinor = 0.0;
    double angleRad = 0.0;
};

/**
 * @brief Status code returned by least-squares geometric fitters.
 */
enum class FitStatus {
    Success,
    InsufficientPoints,
    CollinearOrDegenerate,
    InvalidInput
};

/**
 * @brief 24-bit sRGB color descriptor independent of any windowing API.
 */
struct Color {
    std::uint8_t r = 0;
    std::uint8_t g = 0;
    std::uint8_t b = 0;

    constexpr std::uint32_t packedRgb() const noexcept {
        return (static_cast<std::uint32_t>(r) << 16U) |
               (static_cast<std::uint32_t>(g) << 8U) |
               static_cast<std::uint32_t>(b);
    }
};

namespace colors {
constexpr Color kBackground{255, 255, 255};
constexpr Color kGridInactive{186, 186, 186};
constexpr Color kGridActive{0, 0, 255};
constexpr Color kCirclePreview{90, 140, 240};
constexpr Color kCirclePrimary{0, 0, 180};
constexpr Color kCircleBoundary{225, 25, 25};
constexpr Color kEllipsePrimary{0, 145, 70};
constexpr Color kTextPrimary{45, 45, 45};
constexpr Color kTextMuted{105, 105, 105};
constexpr Color kTextError{195, 25, 25};
constexpr Color kHeaderRule{232, 232, 232};
} // namespace colors

} // namespace geometry
