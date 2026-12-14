#include "TestHarness.h"
#include "geometry/CircleFitter.h"
#include "geometry/LinearAlgebra.h"

#include <cmath>
#include <limits>
#include <vector>

TEST_CASE("GaussianEliminationSolvesPivotedAndRejectsSingularSystems") {
    // Requires row swap because a[0][0] == 0
    const std::vector<std::vector<double>> a = {
        {0.0, 2.0, 1.0},
        {1.0, -2.0, -3.0},
        {-1.0, 1.0, 2.0}
    };
    const std::vector<double> b = {-8.0, 0.0, 3.0};
    std::vector<double> x;
    EXPECT_TRUE(geometry::linalg::solveLinearSystem(a, b, x));
    EXPECT_EQ(x.size(), std::size_t{3});
    // Verify A * x == b
    for (std::size_t r = 0; r < 3; ++r) {
        const double lhs = a[r][0] * x[0] + a[r][1] * x[1] + a[r][2] * x[2];
        EXPECT_NEAR(lhs, b[r], 1e-11);
    }

    // Singular matrix (row 2 = row 0 + row 1)
    const std::vector<std::vector<double>> singular = {
        {1.0, 2.0, 3.0},
        {4.0, 5.0, 6.0},
        {5.0, 7.0, 9.0}
    };
    EXPECT_FALSE(geometry::linalg::solveLinearSystem(singular, {1.0, 2.0, 3.0}, x));

    // Scale invariance for well-conditioned small-magnitude matrix
    const std::vector<std::vector<double>> tiny = {
        {2e-8, 1e-8},
        {1e-8, 3e-8}
    };
    EXPECT_TRUE(geometry::linalg::solveLinearSystem(tiny, {5e-8, 5e-8}, x));
    EXPECT_NEAR(x[0], 2.0, 1e-9);
    EXPECT_NEAR(x[1], 1.0, 1e-9);

    // Invalid inputs
    EXPECT_FALSE(geometry::linalg::solveLinearSystem({}, {}, x));
    EXPECT_FALSE(geometry::linalg::solveLinearSystem(
        {{1.0, 0.0}, {0.0, std::numeric_limits<double>::quiet_NaN()}}, {1.0, 1.0}, x));
}

TEST_CASE("CircleFitterRecoversExactCircleFromThreePointsAndPythagoreanGridPoints") {
    // 3 exact points on circle centered at (10, 5), R = 5
    const auto threePt = geometry::CircleFitter::fit({
        {5.0, 5.0},
        {15.0, 5.0},
        {10.0, 10.0}
    });
    EXPECT_TRUE(threePt.ok());
    EXPECT_NEAR(threePt.circle.center.x, 10.0, 1e-9);
    EXPECT_NEAR(threePt.circle.center.y, 5.0, 1e-9);
    EXPECT_NEAR(threePt.circle.radius, 5.0, 1e-9);
    EXPECT_NEAR(threePt.rmsRadialError, 0.0, 1e-9);

    // 8 integer grid points on exact circle (10, 10), R = 5
    // Canonical equation: x^2 + y^2 - 20x - 20y + 175 = 0
    const auto pyth = geometry::CircleFitter::fit({
        {15.0, 10.0}, {5.0, 10.0}, {10.0, 15.0}, {10.0, 5.0},
        {13.0, 14.0}, {14.0, 13.0}, {7.0, 6.0}, {6.0, 7.0}
    });
    EXPECT_TRUE(pyth.ok());
    EXPECT_NEAR(pyth.circle.center.x, 10.0, 1e-9);
    EXPECT_NEAR(pyth.circle.center.y, 10.0, 1e-9);
    EXPECT_NEAR(pyth.circle.radius, 5.0, 1e-9);
    EXPECT_NEAR(pyth.coeffA, -20.0, 1e-9);
    EXPECT_NEAR(pyth.coeffB, -20.0, 1e-9);
    EXPECT_NEAR(pyth.coeffC, 175.0, 1e-9);
    EXPECT_NEAR(pyth.rmsRadialError, 0.0, 1e-9);
}

TEST_CASE("CircleFitterHandlesOffCenterAndNoisyLeastSquaresPoints") {
    constexpr double kTwoPi = 6.28318530717958647692;
    const geometry::Point2D trueCenter{16.25, 17.5};
    const double trueRadius = 2.25;

    std::vector<geometry::Point2D> exactOffCenter;
    for (int i = 0; i < 10; ++i) {
        const double angle = (kTwoPi * static_cast<double>(i)) / 10.0;
        exactOffCenter.push_back({
            trueCenter.x + trueRadius * std::cos(angle),
            trueCenter.y + trueRadius * std::sin(angle)
        });
    }

    const auto offRes = geometry::CircleFitter::fit(exactOffCenter);
    EXPECT_TRUE(offRes.ok());
    EXPECT_NEAR(offRes.circle.center.x, trueCenter.x, 1e-9);
    EXPECT_NEAR(offRes.circle.center.y, trueCenter.y, 1e-9);
    EXPECT_NEAR(offRes.circle.radius, trueRadius, 1e-9);

    // Balanced radial perturbations around (9.5, 9.5), R = 6.0
    std::vector<geometry::Point2D> noisy;
    for (int i = 0; i < 12; ++i) {
        const double angle = (kTwoPi * static_cast<double>(i)) / 12.0;
        const double r = 6.0 + ((i % 2 == 0) ? 0.2 : -0.2);
        noisy.push_back({9.5 + r * std::cos(angle), 9.5 + r * std::sin(angle)});
    }

    const auto noisyRes = geometry::CircleFitter::fit(noisy);
    EXPECT_TRUE(noisyRes.ok());
    EXPECT_NEAR(noisyRes.circle.center.x, 9.5, 0.05);
    EXPECT_NEAR(noisyRes.circle.center.y, 9.5, 0.05);
    EXPECT_NEAR(noisyRes.circle.radius, 6.0, 0.05);
    EXPECT_NEAR(noisyRes.rmsRadialError, 0.2, 0.05);
}

TEST_CASE("CircleFitterRejectsInsufficientCollinearCoincidentAndInvalidInputs") {
    // Insufficient points (0, 1, 2)
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit({}).status),
              static_cast<int>(geometry::FitStatus::InsufficientPoints));
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit({{1.0, 2.0}}).status),
              static_cast<int>(geometry::FitStatus::InsufficientPoints));
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit({{1.0, 2.0}, {3.0, 4.0}}).status),
              static_cast<int>(geometry::FitStatus::InsufficientPoints));

    // Horizontal, vertical, and diagonal collinear points
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit({{2.0, 5.0}, {7.0, 5.0}, {14.0, 5.0}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit({{8.0, 1.0}, {8.0, 9.0}, {8.0, 18.0}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit(
        {{1.0, 1.0}, {5.0, 5.0}, {12.0, 12.0}, {17.0, 17.0}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));

    // Coincident / duplicate points
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit(
        {{4.0, 4.0}, {4.0, 4.0}, {4.0, 4.0}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit(
        {{4.0, 4.0}, {4.0, 4.0}, {10.0, 10.0}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));

    // Non-finite coordinates
    EXPECT_EQ(static_cast<int>(geometry::CircleFitter::fit(
        {{1.0, 2.0}, {5.0, 6.0}, {std::numeric_limits<double>::infinity(), 3.0}}).status),
              static_cast<int>(geometry::FitStatus::InvalidInput));
}

TEST_CASE("CircleFitterSessionToggleFitErrorAndResetWorkflow") {
    geometry::CircleFitterSession session(20);
    session.grid().setViewportSize(720, 760);

    EXPECT_EQ(session.grid().selectedCount(), std::size_t{0});
    EXPECT_FALSE(session.hasFittedCircle());
    EXPECT_FALSE(session.statusIsError());

    // Pressing G with 0 points fails gracefully
    EXPECT_FALSE(session.generateBestFitCircle());
    EXPECT_FALSE(session.hasFittedCircle());
    EXPECT_TRUE(session.statusIsError());

    // Toggle a point on and back off
    const auto pt0 = session.grid().logicalToCanvas({10.0, 5.0});
    EXPECT_TRUE(session.toggleAtPixel(pt0.x, pt0.y));
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{1});
    EXPECT_TRUE(session.toggleAtPixel(pt0.x, pt0.y));
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{0});

    // Click in empty gap between grid points does nothing
    const auto gap = session.grid().logicalToCanvas({10.5, 10.5});
    EXPECT_FALSE(session.toggleAtPixel(gap.x, gap.y));

    // Select 4 points on circle (10, 10), R = 5
    const std::vector<geometry::Point2D> pts = {
        {15.0, 10.0}, {5.0, 10.0}, {10.0, 15.0}, {10.0, 5.0}
    };
    for (const auto& p : pts) {
        const auto px = session.grid().logicalToCanvas(p);
        EXPECT_TRUE(session.toggleAtPixel(px.x, px.y));
    }
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{4});

    // Generate best-fit circle ('G')
    EXPECT_TRUE(session.generateBestFitCircle());
    EXPECT_TRUE(session.hasFittedCircle());
    EXPECT_FALSE(session.statusIsError());
    EXPECT_NEAR(session.lastFitResult().circle.center.x, 10.0, 1e-9);
    EXPECT_NEAR(session.lastFitResult().circle.center.y, 10.0, 1e-9);
    EXPECT_NEAR(session.lastFitResult().circle.radius, 5.0, 1e-9);

    // Resizing preserves selected points and fitted circle
    session.grid().setViewportSize(980, 560);
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{4});
    EXPECT_TRUE(session.hasFittedCircle());

    // Reset ('C') restores all points to gray and removes fitted circle
    session.reset();
    EXPECT_EQ(session.grid().selectedCount(), std::size_t{0});
    EXPECT_FALSE(session.hasFittedCircle());
    EXPECT_FALSE(session.statusIsError());
}

int main() {
    return test::runAllTests("CircleFitterTests");
}
