#include "TestHarness.h"
#include "geometry/Grid.h"

#include <stdexcept>

TEST_CASE("GridInitializes20x20AllUnselected") {
    geometry::Grid grid;
    EXPECT_EQ(grid.size(), 20);
    EXPECT_EQ(grid.selectedCount(), std::size_t{0});

    for (int row = 0; row < grid.size(); ++row) {
        for (int col = 0; col < grid.size(); ++col) {
            EXPECT_FALSE(grid.isSelected(col, row));
        }
    }
}

TEST_CASE("GridRejectsInvalidSize") {
    EXPECT_THROW(geometry::Grid(1), std::invalid_argument);
    EXPECT_THROW(geometry::Grid(0), std::invalid_argument);
    EXPECT_THROW(geometry::Grid(-5), std::invalid_argument);
}

TEST_CASE("GridSelectionToggleAndReset") {
    geometry::Grid grid;
    EXPECT_TRUE(grid.togglePoint(3, 7));
    EXPECT_TRUE(grid.isSelected(3, 7));
    EXPECT_EQ(grid.selectedCount(), std::size_t{1});

    EXPECT_FALSE(grid.togglePoint(3, 7));
    EXPECT_FALSE(grid.isSelected(3, 7));
    EXPECT_EQ(grid.selectedCount(), std::size_t{0});

    grid.setSelected(0, 0, true);
    grid.setSelected(19, 19, true);
    grid.setSelected(-1, 5, true);  // Out-of-bounds ignored safely
    grid.setSelected(20, 5, true);  // Out-of-bounds ignored safely
    EXPECT_EQ(grid.selectedCount(), std::size_t{2});

    const auto pts = grid.selectedPoints();
    EXPECT_EQ(pts.size(), std::size_t{2});
    EXPECT_NEAR(pts[0].x, 0.0, 1e-12);
    EXPECT_NEAR(pts[0].y, 0.0, 1e-12);
    EXPECT_NEAR(pts[1].x, 19.0, 1e-12);
    EXPECT_NEAR(pts[1].y, 19.0, 1e-12);

    grid.reset();
    EXPECT_EQ(grid.selectedCount(), std::size_t{0});
}

TEST_CASE("CoordinateTransformsPreserveAspectRatioAndContinuousPrecision") {
    geometry::Grid grid(20);

    // Wide non-square viewport
    grid.setViewportSize(1280, 620);
    const geometry::Point2D p0 = grid.logicalToCanvas({0.0, 0.0});
    const geometry::Point2D p1 = grid.logicalToCanvas({1.0, 0.0});
    const geometry::Point2D p2 = grid.logicalToCanvas({0.0, 1.0});

    const double dx = p1.x - p0.x;
    const double dy = p2.y - p0.y;
    EXPECT_NEAR(dx, dy, 1e-9);
    EXPECT_NEAR(dx, grid.stepPixels(), 1e-9);

    // Tall non-square viewport
    grid.setViewportSize(500, 960);
    const geometry::Point2D q0 = grid.logicalToCanvas({0.0, 0.0});
    const geometry::Point2D q1 = grid.logicalToCanvas({1.0, 0.0});
    const geometry::Point2D q2 = grid.logicalToCanvas({0.0, 1.0});
    EXPECT_NEAR(q1.x - q0.x, q2.y - q0.y, 1e-9);

    // Fractional coordinates must round-trip without snapping to integer grid points
    const geometry::Point2D fractional{7.375, 11.625};
    const geometry::Point2D canvasPt = grid.logicalToCanvas(fractional);
    const geometry::Point2D backToLogical = grid.canvasToLogical(canvasPt.x, canvasPt.y);
    EXPECT_NEAR(backToLogical.x, fractional.x, 1e-9);
    EXPECT_NEAR(backToLogical.y, fractional.y, 1e-9);
}

TEST_CASE("HitTestDetectsNearPointsAndRejectsEmptyGaps") {
    geometry::Grid grid(20);
    grid.setViewportSize(720, 760);

    const geometry::Point2D pt = grid.logicalToCanvas({10.0, 14.0});
    geometry::GridIndex hit{};
    EXPECT_TRUE(grid.hitTestPoint(pt.x + 2.0, pt.y - 2.0, hit));
    EXPECT_EQ(hit.col, 10);
    EXPECT_EQ(hit.row, 14);

    // Midpoint between 4 grid points should not hit any dot
    const geometry::Point2D gap = grid.logicalToCanvas({10.5, 14.5});
    EXPECT_FALSE(grid.hitTestPoint(gap.x, gap.y, hit));

    // Outside the 20x20 grid bounds
    const geometry::Point2D outside = grid.logicalToCanvas({-1.0, 5.0});
    EXPECT_FALSE(grid.hitTestPoint(outside.x, outside.y, hit));
}

int main() {
    return test::runAllTests("GridTests");
}
