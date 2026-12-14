#include "TestHarness.h"
#include "geometry/CircleRasterizer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <utility>

namespace {

bool containsPoint(const std::vector<geometry::GridIndex>& pts, int col, int row) {
    return std::find(pts.begin(), pts.end(), geometry::GridIndex{col, row}) != pts.end();
}

} // namespace

TEST_CASE("VoronoiCellDistanceFormulasMatchAnalyticalValues") {
    // Point inside cell (5, 5): [4.5, 5.5] x [4.5, 5.5]
    const geometry::Point2D inside{5.2, 4.8};
    EXPECT_NEAR(geometry::CircleRasterizer::minDistanceToVoronoiCell(inside, 5, 5), 0.0, 1e-12);
    // Farthest corner is (4.5, 5.5): dx = 0.7, dy = 0.7 -> sqrt(0.98)
    EXPECT_NEAR(geometry::CircleRasterizer::maxDistanceToVoronoiCell(inside, 5, 5),
                std::hypot(0.7, 0.7),
                1e-12);

    // Point outside cell (10, 10): [9.5, 10.5] x [9.5, 10.5]
    const geometry::Point2D outside{6.5, 10.0};
    EXPECT_NEAR(geometry::CircleRasterizer::minDistanceToVoronoiCell(outside, 10, 10), 3.0, 1e-12);
    // Farthest corners are (10.5, 9.5) and (10.5, 10.5): dx = 4.0, dy = 0.5
    EXPECT_NEAR(geometry::CircleRasterizer::maxDistanceToVoronoiCell(outside, 10, 10),
                std::hypot(4.0, 0.5),
                1e-12);
}

TEST_CASE("RasterizeCircleCenteredAtGridPointHas8WaySymmetry") {
    geometry::CircleRasterizer rasterizer(20);
    const geometry::Circle c{{10.0, 10.0}, 3.0};
    const geometry::RasterizationResult res = rasterizer.rasterize(c);

    EXPECT_TRUE(res.hasSelectedPoints);
    EXPECT_TRUE(containsPoint(res.selectedPoints, 10, 7));
    EXPECT_TRUE(containsPoint(res.selectedPoints, 10, 13));
    EXPECT_TRUE(containsPoint(res.selectedPoints, 7, 10));
    EXPECT_TRUE(containsPoint(res.selectedPoints, 13, 10));

    // Verify 8-fold symmetry around (10, 10)
    std::set<std::pair<int, int>> ptSet;
    for (const auto& idx : res.selectedPoints) {
        ptSet.emplace(idx.col, idx.row);
    }
    for (const auto& idx : res.selectedPoints) {
        const int dx = idx.col - 10;
        const int dy = idx.row - 10;
        EXPECT_TRUE(ptSet.count({10 - dx, 10 + dy}) == 1U);
        EXPECT_TRUE(ptSet.count({10 + dx, 10 - dy}) == 1U);
        EXPECT_TRUE(ptSet.count({10 + dy, 10 + dx}) == 1U);
    }

    // Distance to (12, 12) is sqrt(8) = 2.828427..., check cell [11.5, 12.5]^2:
    // d_min = hypot(1.5, 1.5) = 2.1213, d_max = hypot(2.5, 2.5) = 3.5355 -> selected!
    EXPECT_TRUE(containsPoint(res.selectedPoints, 12, 12));
    // Distance to (10, 10) is 0, d_max = hypot(0.5, 0.5) = 0.707 < 3.0 -> not selected
    EXPECT_FALSE(containsPoint(res.selectedPoints, 10, 10));

    // Inner radius for R=3 around (10,10): closest selected point is (12, 12) at sqrt(8) ≈ 2.8284
    // Outermost selected point is (13, 12) (cell d_min = hypot(2.5, 1.5) = 2.9155 <= 3.0)
    // at distance hypot(3, 2) = sqrt(13) ≈ 3.6056
    EXPECT_TRUE(containsPoint(res.selectedPoints, 13, 12));
    EXPECT_FALSE(containsPoint(res.selectedPoints, 13, 13));
    EXPECT_NEAR(res.innerRadius, std::hypot(2.0, 2.0), 1e-12);
    EXPECT_NEAR(res.outerRadius, std::hypot(3.0, 2.0), 1e-12);
}

TEST_CASE("RasterizeCircleCenteredBetweenGridPointsDoesNotSnap") {
    geometry::CircleRasterizer rasterizer(20);
    const geometry::Circle c{{9.5, 9.5}, 0.5};
    const geometry::RasterizationResult res = rasterizer.rasterize(c);

    // Center must remain un-snapped
    EXPECT_NEAR(res.userCircle.center.x, 9.5, 1e-12);
    EXPECT_NEAR(res.userCircle.center.y, 9.5, 1e-12);

    // Exactly the 4 surrounding grid points own cells touching (9.5, 9.5) within radius 0.5
    EXPECT_EQ(res.selectedPoints.size(), std::size_t{4});
    EXPECT_TRUE(containsPoint(res.selectedPoints, 9, 9));
    EXPECT_TRUE(containsPoint(res.selectedPoints, 10, 9));
    EXPECT_TRUE(containsPoint(res.selectedPoints, 9, 10));
    EXPECT_TRUE(containsPoint(res.selectedPoints, 10, 10));

    const double expectedDist = std::hypot(0.5, 0.5);
    EXPECT_NEAR(res.innerRadius, expectedDist, 1e-12);
    EXPECT_NEAR(res.outerRadius, expectedDist, 1e-12);
}

TEST_CASE("RasterizeNonGridFractionalCircleExhaustivelyMatchesVoronoiDefinition") {
    geometry::CircleRasterizer rasterizer(20);
    const geometry::Circle c{{8.37, 11.64}, 4.25};
    const geometry::RasterizationResult res = rasterizer.rasterize(c);

    EXPECT_TRUE(res.hasSelectedPoints);
    std::set<std::pair<int, int>> selected;
    for (const auto& idx : res.selectedPoints) {
        selected.emplace(idx.col, idx.row);
    }

    double expectedMin = std::numeric_limits<double>::infinity();
    double expectedMax = 0.0;
    for (int row = 0; row < 20; ++row) {
        for (int col = 0; col < 20; ++col) {
            const double dMin =
                geometry::CircleRasterizer::minDistanceToVoronoiCell(c.center, col, row);
            const double dMax =
                geometry::CircleRasterizer::maxDistanceToVoronoiCell(c.center, col, row);
            const bool shouldSelect = (c.radius >= dMin - 1e-9 && c.radius <= dMax + 1e-9);
            EXPECT_EQ(selected.count({col, row}) == 1U, shouldSelect);
            if (shouldSelect) {
                const double dist =
                    c.center.distanceTo({static_cast<double>(col), static_cast<double>(row)});
                expectedMin = std::min(expectedMin, dist);
                expectedMax = std::max(expectedMax, dist);
            }
        }
    }
    EXPECT_NEAR(res.innerRadius, expectedMin, 1e-12);
    EXPECT_NEAR(res.outerRadius, expectedMax, 1e-12);
}

TEST_CASE("RasterizeSmallAndZeroRadiusCircles") {
    geometry::CircleRasterizer rasterizer(20);

    // Small radius strictly inside cell (5, 6)
    const auto smallRes = rasterizer.rasterize(geometry::Circle{{5.2, 6.1}, 0.1});
    EXPECT_TRUE(smallRes.hasSelectedPoints);
    EXPECT_EQ(smallRes.selectedPoints.size(), std::size_t{1});
    EXPECT_EQ(smallRes.selectedPoints[0], (geometry::GridIndex{5, 6}));
    EXPECT_NEAR(smallRes.innerRadius, std::hypot(0.2, 0.1), 1e-12);
    EXPECT_NEAR(smallRes.outerRadius, std::hypot(0.2, 0.1), 1e-12);

    // Zero radius at fractional coordinate
    const auto zeroFrac = rasterizer.rasterize(geometry::Circle{{4.2, 8.3}, 0.0});
    EXPECT_TRUE(zeroFrac.hasSelectedPoints);
    EXPECT_EQ(zeroFrac.selectedPoints.size(), std::size_t{1});
    EXPECT_EQ(zeroFrac.selectedPoints[0], (geometry::GridIndex{4, 8}));
    EXPECT_NEAR(zeroFrac.innerRadius, std::hypot(0.2, 0.3), 1e-12);
    EXPECT_NEAR(zeroFrac.outerRadius, std::hypot(0.2, 0.3), 1e-12);

    // Zero radius at exact grid point
    const auto zeroExact = rasterizer.rasterize(geometry::Circle{{4.0, 8.0}, 0.0});
    EXPECT_TRUE(zeroExact.hasSelectedPoints);
    EXPECT_EQ(zeroExact.selectedPoints.size(), std::size_t{1});
    EXPECT_NEAR(zeroExact.innerRadius, 0.0, 1e-12);
    EXPECT_NEAR(zeroExact.outerRadius, 0.0, 1e-12);
}

TEST_CASE("RasterizeLargeAndPartiallyOrFullyOutsideCircles") {
    geometry::CircleRasterizer rasterizer(20);

    // Large radius reaching outer borders of the 20x20 grid
    const auto largeRes = rasterizer.rasterize(geometry::Circle{{9.5, 9.5}, 12.0});
    EXPECT_TRUE(largeRes.hasSelectedPoints);
    for (const auto& idx : largeRes.selectedPoints) {
        EXPECT_TRUE(idx.col >= 0 && idx.col < 20);
        EXPECT_TRUE(idx.row >= 0 && idx.row < 20);
    }

    // Center outside grid, arc intersects left column
    const auto partialRes = rasterizer.rasterize(geometry::Circle{{-2.0, 10.0}, 4.0});
    EXPECT_TRUE(partialRes.hasSelectedPoints);
    EXPECT_TRUE(containsPoint(partialRes.selectedPoints, 2, 10));
    EXPECT_TRUE(partialRes.innerRadius >= 2.0);
    EXPECT_TRUE(partialRes.outerRadius >= partialRes.innerRadius);

    // Completely outside grid
    const auto outsideRes = rasterizer.rasterize(geometry::Circle{{-10.0, -10.0}, 3.0});
    EXPECT_FALSE(outsideRes.hasSelectedPoints);
    EXPECT_TRUE(outsideRes.selectedPoints.empty());
    EXPECT_NEAR(outsideRes.innerRadius, 0.0, 1e-12);
    EXPECT_NEAR(outsideRes.outerRadius, 0.0, 1e-12);

    // Invalid negative radius
    const auto invalidRes = rasterizer.rasterize(geometry::Circle{{5.0, 5.0}, -1.0});
    EXPECT_FALSE(invalidRes.hasSelectedPoints);
    EXPECT_TRUE(invalidRes.selectedPoints.empty());
}

TEST_CASE("MouseDragSessionLifecycleResetAndResizePreservation") {
    geometry::RasterizerSession session(20);
    session.grid().setViewportSize(900, 600);

    // Choose a fractional non-grid center in logical space and convert to pixel space
    const geometry::Point2D centerLogical{10.35, 9.72};
    const geometry::Point2D edgeMidLogical{10.35, 12.72};
    const geometry::Point2D edgeEndLogical{14.35, 9.72};

    const geometry::Point2D centerPx = session.grid().logicalToCanvas(centerLogical);
    const geometry::Point2D midPx = session.grid().logicalToCanvas(edgeMidLogical);
    const geometry::Point2D endPx = session.grid().logicalToCanvas(edgeEndLogical);

    // Mouse down begins drag without snapping center
    session.beginDrag(centerPx.x, centerPx.y);
    EXPECT_TRUE(session.isDragging());
    EXPECT_FALSE(session.hasFinalResult());
    EXPECT_NEAR(session.activeCircle().center.x, centerLogical.x, 1e-9);
    EXPECT_NEAR(session.activeCircle().center.y, centerLogical.y, 1e-9);
    EXPECT_NEAR(session.activeCircle().radius, 0.0, 1e-9);
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{0});

    // Mouse move updates preview radius without prematurely highlighting grid points
    session.updateDrag(midPx.x, midPx.y);
    EXPECT_TRUE(session.isDragging());
    EXPECT_NEAR(session.activeCircle().radius, 3.0, 1e-9);
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{0});

    // Mouse release finalizes selection and inner/outer radii
    session.endDrag(endPx.x, endPx.y);
    EXPECT_FALSE(session.isDragging());
    EXPECT_TRUE(session.hasFinalResult());
    EXPECT_NEAR(session.lastResult().userCircle.radius, 4.0, 1e-9);
    EXPECT_TRUE(session.lastResult().hasSelectedPoints);
    EXPECT_EQ(session.grid().selectedCount(), session.lastResult().selectedPoints.size());

    // Resizing window preserves logical geometry and selected points
    session.grid().setViewportSize(640, 820);
    EXPECT_EQ(session.grid().selectedCount(), session.lastResult().selectedPoints.size());
    EXPECT_NEAR(session.lastResult().userCircle.center.x, centerLogical.x, 1e-9);
    EXPECT_NEAR(session.lastResult().userCircle.center.y, centerLogical.y, 1e-9);

    // Starting a new drag resets previous selection and clears old result
    const geometry::Point2D newCenterLogical{3.25, 4.8};
    const geometry::Point2D newCenterPx = session.grid().logicalToCanvas(newCenterLogical);
    session.beginDrag(newCenterPx.x, newCenterPx.y);
    EXPECT_TRUE(session.isDragging());
    EXPECT_FALSE(session.hasFinalResult());
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{0});
    EXPECT_NEAR(session.activeCircle().center.x, newCenterLogical.x, 1e-9);
    EXPECT_NEAR(session.activeCircle().center.y, newCenterLogical.y, 1e-9);
}

int main() {
    return test::runAllTests("CircleRasterizerTests");
}
