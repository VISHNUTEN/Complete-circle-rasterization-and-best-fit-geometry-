#include "TestHarness.h"
#include "geometry/EllipseFitter.h"
#include "geometry/LinearAlgebra.h"

#include <cmath>
#include <limits>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647692;

std::vector<geometry::Point2D> sampleEllipse(const geometry::Ellipse& e,
                                             int count,
                                             double radialOffset = 0.0) {
    std::vector<geometry::Point2D> pts;
    pts.reserve(static_cast<std::size_t>(count));
    const double cosT = std::cos(e.angleRad);
    const double sinT = std::sin(e.angleRad);

    for (int i = 0; i < count; ++i) {
        const double phi = (kTwoPi * static_cast<double>(i)) / static_cast<double>(count);
        const double delta = (radialOffset == 0.0) ? 0.0 : ((i % 2 == 0) ? radialOffset : -radialOffset);
        const double lx = (e.semiMajor + delta) * std::cos(phi);
        const double ly = (e.semiMinor + delta) * std::sin(phi);
        pts.push_back(geometry::Point2D{
            e.center.x + lx * cosT - ly * sinT,
            e.center.y + lx * sinT + ly * cosT
        });
    }
    return pts;
}

void expectAnglesEquivalent(double actualRad, double expectedRad, double tol) {
    // Major axis orientation is modulo pi.
    const double sinDiff = std::fabs(std::sin(actualRad - expectedRad));
    EXPECT_TRUE(sinDiff <= tol);
}

void expectValidEllipseParameters(const geometry::EllipseFitResult& res) {
    EXPECT_TRUE(res.ok());
    EXPECT_TRUE(std::isfinite(res.ellipse.center.x));
    EXPECT_TRUE(std::isfinite(res.ellipse.center.y));
    EXPECT_TRUE(std::isfinite(res.ellipse.semiMajor));
    EXPECT_TRUE(std::isfinite(res.ellipse.semiMinor));
    EXPECT_TRUE(std::isfinite(res.ellipse.angleRad));
    EXPECT_TRUE(std::isfinite(res.rmsError));
    EXPECT_TRUE(res.ellipse.semiMajor > 0.0);
    EXPECT_TRUE(res.ellipse.semiMinor > 0.0);
    EXPECT_TRUE(res.ellipse.semiMajor >= res.ellipse.semiMinor);
}

} // namespace

TEST_CASE("JacobiEigensolverDiagonalizesSymmetric3x3MatrixAccurately") {
    const std::vector<std::vector<double>> sym = {
        {3.0, 1.0, 0.0},
        {1.0, 3.0, 1.0},
        {0.0, 1.0, 3.0}
    };
    std::vector<double> eigVals;
    std::vector<std::vector<double>> eigVecs;
    EXPECT_TRUE(geometry::linalg::jacobiEigenSymmetric(sym, eigVals, eigVecs));
    EXPECT_EQ(eigVals.size(), std::size_t{3});

    // Eigenvalues of tridiagonal [1, 3, 1] are 3 - sqrt(2), 3, 3 + sqrt(2).
    const double sqrt2 = std::sqrt(2.0);
    EXPECT_NEAR(eigVals[0], 3.0 - sqrt2, 1e-12);
    EXPECT_NEAR(eigVals[1], 3.0, 1e-12);
    EXPECT_NEAR(eigVals[2], 3.0 + sqrt2, 1e-12);

    // Verify A * v_k == lambda_k * v_k and orthonormality.
    for (std::size_t k = 0; k < 3; ++k) {
        double normSq = 0.0;
        for (std::size_t r = 0; r < 3; ++r) {
            normSq += eigVecs[r][k] * eigVecs[r][k];
            double av = 0.0;
            for (std::size_t c = 0; c < 3; ++c) {
                av += sym[r][c] * eigVecs[c][k];
            }
            EXPECT_NEAR(av, eigVals[k] * eigVecs[r][k], 1e-11);
        }
        EXPECT_NEAR(normSq, 1.0, 1e-12);
    }

    EXPECT_FALSE(geometry::linalg::jacobiEigenSymmetric({}, eigVals, eigVecs));
    EXPECT_FALSE(geometry::linalg::jacobiEigenSymmetric(
        {{1.0, 0.0}, {0.0, std::numeric_limits<double>::quiet_NaN()}}, eigVals, eigVecs));
}

TEST_CASE("ExactAxisAlignedTranslatedAndScaledEllipses") {
    // Axis-aligned at origin
    const geometry::Ellipse e1{{0.0, 0.0}, 5.0, 3.0, 0.0};
    const auto r1 = geometry::EllipseFitter::fit(sampleEllipse(e1, 12));
    expectValidEllipseParameters(r1);
    EXPECT_NEAR(r1.ellipse.center.x, 0.0, 1e-9);
    EXPECT_NEAR(r1.ellipse.center.y, 0.0, 1e-9);
    EXPECT_NEAR(r1.ellipse.semiMajor, 5.0, 1e-9);
    EXPECT_NEAR(r1.ellipse.semiMinor, 3.0, 1e-9);
    expectAnglesEquivalent(r1.ellipse.angleRad, 0.0, 1e-9);
    EXPECT_NEAR(r1.rmsError, 0.0, 1e-9);

    // Translated ellipse on 20x20 grid scale
    const geometry::Ellipse e2{{11.5, 8.25}, 6.0, 2.5, 0.0};
    const auto r2 = geometry::EllipseFitter::fit(sampleEllipse(e2, 10));
    expectValidEllipseParameters(r2);
    EXPECT_NEAR(r2.ellipse.center.x, 11.5, 1e-9);
    EXPECT_NEAR(r2.ellipse.center.y, 8.25, 1e-9);
    EXPECT_NEAR(r2.ellipse.semiMajor, 6.0, 1e-9);
    EXPECT_NEAR(r2.ellipse.semiMinor, 2.5, 1e-9);
    expectAnglesEquivalent(r2.ellipse.angleRad, 0.0, 1e-9);

    // Minimum 5-point exact ellipse recovery
    const geometry::Ellipse e5{{9.5, 10.5}, 5.5, 3.0, 0.35};
    const auto r5 = geometry::EllipseFitter::fit(sampleEllipse(e5, 5));
    expectValidEllipseParameters(r5);
    EXPECT_NEAR(r5.ellipse.center.x, e5.center.x, 1e-8);
    EXPECT_NEAR(r5.ellipse.center.y, e5.center.y, 1e-8);
    EXPECT_NEAR(r5.ellipse.semiMajor, e5.semiMajor, 1e-8);
    EXPECT_NEAR(r5.ellipse.semiMinor, e5.semiMinor, 1e-8);
    expectAnglesEquivalent(r5.ellipse.angleRad, e5.angleRad, 1e-8);
    EXPECT_NEAR(r5.rmsError, 0.0, 1e-8);
}

TEST_CASE("RotatedEllipsesAcrossMultipleAngles") {
    const std::vector<double> anglesDeg = {-70.0, -30.0, 0.0, 25.0, 45.0, 80.0, 90.0, 135.0};
    for (double deg : anglesDeg) {
        const double rad = deg * (kPi / 180.0);
        const geometry::Ellipse target{{9.25, 10.75}, 6.5, 2.8, rad};
        const auto res = geometry::EllipseFitter::fit(sampleEllipse(target, 16));

        expectValidEllipseParameters(res);
        EXPECT_NEAR(res.ellipse.center.x, target.center.x, 1e-9);
        EXPECT_NEAR(res.ellipse.center.y, target.center.y, 1e-9);
        EXPECT_NEAR(res.ellipse.semiMajor, target.semiMajor, 1e-9);
        EXPECT_NEAR(res.ellipse.semiMinor, target.semiMinor, 1e-9);
        expectAnglesEquivalent(res.ellipse.angleRad, rad, 1e-9);
        EXPECT_NEAR(res.rmsError, 0.0, 1e-9);
    }
}

TEST_CASE("NoisyEllipseFitRecoversCloseParametersWithBoundedError") {
    const geometry::Ellipse truth{{10.0, 9.5}, 6.0, 3.5, 0.42};
    const auto noisyPts = sampleEllipse(truth, 24, 0.12);
    const auto res = geometry::EllipseFitter::fit(noisyPts);

    expectValidEllipseParameters(res);
    EXPECT_NEAR(res.ellipse.center.x, truth.center.x, 0.15);
    EXPECT_NEAR(res.ellipse.center.y, truth.center.y, 0.15);
    EXPECT_NEAR(res.ellipse.semiMajor, truth.semiMajor, 0.15);
    EXPECT_NEAR(res.ellipse.semiMinor, truth.semiMinor, 0.15);
    expectAnglesEquivalent(res.ellipse.angleRad, truth.angleRad, 0.05);
    EXPECT_TRUE(res.rmsError > 0.0 && res.rmsError < 0.25);
}

TEST_CASE("NumericalStabilityWithLargeSmallNearlyCircularAndEccentricEllipses") {
    // Large offset & scale
    const geometry::Ellipse large{{1.0e6, -2.0e6}, 500.0, 200.0, 0.6};
    const auto rLarge = geometry::EllipseFitter::fit(sampleEllipse(large, 16));
    expectValidEllipseParameters(rLarge);
    EXPECT_NEAR(rLarge.ellipse.center.x, large.center.x, 1e-4);
    EXPECT_NEAR(rLarge.ellipse.center.y, large.center.y, 1e-4);
    EXPECT_NEAR(rLarge.ellipse.semiMajor, large.semiMajor, 1e-6);
    EXPECT_NEAR(rLarge.ellipse.semiMinor, large.semiMinor, 1e-6);
    expectAnglesEquivalent(rLarge.ellipse.angleRad, large.angleRad, 1e-8);

    // Small scale
    const geometry::Ellipse small{{1.0e-6, -2.0e-6}, 5.0e-7, 2.0e-7, -0.4};
    const auto rSmall = geometry::EllipseFitter::fit(sampleEllipse(small, 16));
    expectValidEllipseParameters(rSmall);
    EXPECT_NEAR(rSmall.ellipse.center.x, small.center.x, 1e-14);
    EXPECT_NEAR(rSmall.ellipse.center.y, small.center.y, 1e-14);
    EXPECT_NEAR(rSmall.ellipse.semiMajor, small.semiMajor, 1e-14);
    EXPECT_NEAR(rSmall.ellipse.semiMinor, small.semiMinor, 1e-14);
    expectAnglesEquivalent(rSmall.ellipse.angleRad, small.angleRad, 1e-8);

    // Nearly circular ellipse
    const geometry::Ellipse nearCircle{{9.5, 9.5}, 5.0, 4.99, 0.7};
    const auto rNear = geometry::EllipseFitter::fit(sampleEllipse(nearCircle, 16));
    expectValidEllipseParameters(rNear);
    EXPECT_NEAR(rNear.ellipse.center.x, 9.5, 1e-8);
    EXPECT_NEAR(rNear.ellipse.center.y, 9.5, 1e-8);
    EXPECT_NEAR(rNear.ellipse.semiMajor, 5.0, 1e-8);
    EXPECT_NEAR(rNear.ellipse.semiMinor, 4.99, 1e-8);

    // Exact circle is a valid special case of an ellipse (a == b)
    const geometry::Ellipse exactCircle{{10.0, 10.0}, 5.0, 5.0, 0.0};
    const auto rCircle = geometry::EllipseFitter::fit(sampleEllipse(exactCircle, 12));
    expectValidEllipseParameters(rCircle);
    EXPECT_NEAR(rCircle.ellipse.center.x, 10.0, 1e-9);
    EXPECT_NEAR(rCircle.ellipse.center.y, 10.0, 1e-9);
    EXPECT_NEAR(rCircle.ellipse.semiMajor, 5.0, 1e-9);
    EXPECT_NEAR(rCircle.ellipse.semiMinor, 5.0, 1e-9);

    // Highly eccentric (100:1) rotated ellipse
    const geometry::Ellipse eccentric{{10.0, 10.0}, 20.0, 0.2, 0.52};
    const auto rEcc = geometry::EllipseFitter::fit(sampleEllipse(eccentric, 18));
    expectValidEllipseParameters(rEcc);
    EXPECT_NEAR(rEcc.ellipse.center.x, eccentric.center.x, 1e-8);
    EXPECT_NEAR(rEcc.ellipse.center.y, eccentric.center.y, 1e-8);
    EXPECT_NEAR(rEcc.ellipse.semiMajor, eccentric.semiMajor, 1e-8);
    EXPECT_NEAR(rEcc.ellipse.semiMinor, eccentric.semiMinor, 1e-8);
    expectAnglesEquivalent(rEcc.ellipse.angleRad, eccentric.angleRad, 1e-8);
}

TEST_CASE("DegenerateAndInvalidInputsAreRejectedCleanly") {
    // Empty and insufficient (< 5)
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({}).status),
              static_cast<int>(geometry::FitStatus::InsufficientPoints));
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({{0, 0}, {1, 0}, {0, 1}, {1, 1}}).status),
              static_cast<int>(geometry::FitStatus::InsufficientPoints));

    // All points identical
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit(
        {{5, 5}, {5, 5}, {5, 5}, {5, 5}, {5, 5}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));

    // Duplicate-only input providing fewer than 5 distinct points
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit(
        {{0, 0}, {0, 0}, {4, 0}, {4, 0}, {0, 3}, {4, 3}}).status),
              static_cast<int>(geometry::FitStatus::InsufficientPoints));

    // Collinear points (horizontal, vertical, diagonal)
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit(
        {{1, 4}, {3, 4}, {6, 4}, {9, 4}, {14, 4}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit(
        {{7, 1}, {7, 4}, {7, 8}, {7, 12}, {7, 17}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit(
        {{1, 1}, {3, 3}, {6, 6}, {10, 10}, {15, 15}}).status),
              static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));

    // Nearly collinear points (minor spread below threshold)
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({
        {0.0, 0.0}, {2.0, 1e-8}, {4.0, -1e-8}, {6.0, 1e-8}, {8.0, 0.0}
    }).status), static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));

    // 4 collinear points + 1 off-line point -> degenerate line pair, not a unique ellipse
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({
        {1.0, 2.0}, {3.0, 2.0}, {5.0, 2.0}, {7.0, 2.0}, {4.0, 8.0}
    }).status), static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));

    // 5 exact points on a hyperbola x*y = 1 -> 4AC - B^2 < 0
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({
        {-2.0, -0.5}, {-1.0, -1.0}, {1.0, 1.0}, {2.0, 0.5}, {4.0, 0.25}
    }).status), static_cast<int>(geometry::FitStatus::CollinearOrDegenerate));

    // Non-finite coordinates (NaN, +Inf, -Inf)
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({
        {0, 0}, {1, 0}, {0, 1}, {1, 1}, {std::numeric_limits<double>::quiet_NaN(), 2.0}
    }).status), static_cast<int>(geometry::FitStatus::InvalidInput));
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({
        {0, 0}, {1, 0}, {0, 1}, {1, 1}, {2.0, std::numeric_limits<double>::infinity()}
    }).status), static_cast<int>(geometry::FitStatus::InvalidInput));
    EXPECT_EQ(static_cast<int>(geometry::EllipseFitter::fit({
        {0, 0}, {1, 0}, {0, 1}, {1, 1}, {-std::numeric_limits<double>::infinity(), 2.0}
    }).status), static_cast<int>(geometry::FitStatus::InvalidInput));
}

int main() {
    return test::runAllTests("EllipseFitterTests");
}
