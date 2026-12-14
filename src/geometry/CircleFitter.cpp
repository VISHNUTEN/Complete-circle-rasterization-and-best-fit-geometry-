#include "geometry/CircleFitter.h"
#include "geometry/LinearAlgebra.h"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace geometry {

namespace {
constexpr std::size_t kMinPointsForCircle = 3;
constexpr double kCollinearityRatioTol = 1e-10;
constexpr double kMinRadiusSquared = 1e-12;
} // namespace

CircleFitResult CircleFitter::fit(const std::vector<Point2D>& points) {
    CircleFitResult result{};
    result.pointCount = points.size();

    if (points.size() < kMinPointsForCircle) {
        result.status = FitStatus::InsufficientPoints;
        return result;
    }

    double sumX = 0.0;
    double sumY = 0.0;
    for (const Point2D& pt : points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
            result.status = FitStatus::InvalidInput;
            return result;
        }
        sumX += pt.x;
        sumY += pt.y;
    }

    const double invN = 1.0 / static_cast<double>(points.size());
    const double meanX = sumX * invN;
    const double meanY = sumY * invN;

    // Accumulate 3x3 normal equations M^T M * [A', B', C']^T = M^T b in shifted coordinates.
    double suu = 0.0;
    double suv = 0.0;
    double svv = 0.0;
    double su = 0.0;
    double sv = 0.0;
    double rhs0 = 0.0;
    double rhs1 = 0.0;
    double rhs2 = 0.0;

    for (const Point2D& pt : points) {
        const double u = pt.x - meanX;
        const double v = pt.y - meanY;
        const double r2 = u * u + v * v;

        suu += u * u;
        suv += u * v;
        svv += v * v;
        su += u;
        sv += v;

        rhs0 -= u * r2;
        rhs1 -= v * r2;
        rhs2 -= r2;
    }

    // Scale-invariant collinearity / coincidence check on the 2x2 scatter matrix.
    const double trace = suu + svv;
    if (trace <= constants::kEpsilon) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }
    const double det2 = suu * svv - suv * suv;
    const double halfTrace = 0.5 * trace;
    if (det2 <= kCollinearityRatioTol * halfTrace * halfTrace) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const double nDouble = static_cast<double>(points.size());
    const std::vector<std::vector<double>> normalMatrix = {
        {suu, suv, su},
        {suv, svv, sv},
        {su,  sv,  nDouble}
    };
    const std::vector<double> rhs = {rhs0, rhs1, rhs2};

    std::vector<double> theta;
    if (!linalg::solveLinearSystem(normalMatrix, rhs, theta)) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const double aPrime = theta[0];
    const double bPrime = theta[1];
    const double cPrime = theta[2];

    const double uc = -0.5 * aPrime;
    const double vc = -0.5 * bPrime;
    const double radiusSquared = uc * uc + vc * vc - cPrime;

    if (!std::isfinite(radiusSquared) || radiusSquared <= kMinRadiusSquared) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const double radius = std::sqrt(radiusSquared);
    const Point2D center{meanX + uc, meanY + vc};

    double sumSqRadialError = 0.0;
    for (const Point2D& pt : points) {
        const double radialErr = pt.distanceTo(center) - radius;
        sumSqRadialError += radialErr * radialErr;
    }

    result.status = FitStatus::Success;
    result.circle = Circle{center, radius};
    result.coeffA = -2.0 * center.x;
    result.coeffB = -2.0 * center.y;
    result.coeffC = center.x * center.x + center.y * center.y - radiusSquared;
    result.rmsRadialError = std::sqrt(sumSqRadialError * invN);
    return result;
}

CircleFitterSession::CircleFitterSession(int gridSize)
    : grid_(gridSize) {
    reset();
}

bool CircleFitterSession::toggleAtPixel(double pixelX, double pixelY) {
    GridIndex hit{};
    if (!grid_.hitTestPoint(pixelX, pixelY, hit)) {
        return false;
    }

    const bool nowSelected = grid_.togglePoint(hit.col, hit.row);
    hasFittedCircle_ = false;
    lastResult_ = CircleFitResult{};
    statusIsError_ = false;

    std::ostringstream oss;
    oss << (nowSelected ? "Selected (" : "Deselected (") << hit.col << ", " << hit.row
        << ") | Selected=" << grid_.selectedCount() << " pts - press G to fit circle, C to clear";
    statusMessage_ = oss.str();
    return true;
}

bool CircleFitterSession::generateBestFitCircle() {
    const std::vector<Point2D> points = grid_.selectedPoints();
    lastResult_ = CircleFitter::fit(points);

    if (lastResult_.ok()) {
        hasFittedCircle_ = true;
        statusIsError_ = false;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2)
            << "Best-fit circle (" << lastResult_.pointCount << " pts): Center=("
            << lastResult_.circle.center.x << ", " << lastResult_.circle.center.y
            << ")  R=" << lastResult_.circle.radius
            << "  RMS error=" << std::setprecision(4) << lastResult_.rmsRadialError;
        statusMessage_ = oss.str();
        return true;
    }

    hasFittedCircle_ = false;
    statusIsError_ = true;

    std::ostringstream oss;
    switch (lastResult_.status) {
    case FitStatus::InsufficientPoints:
        oss << "Cannot fit circle: select at least 3 points (currently "
            << points.size() << " selected).";
        break;
    case FitStatus::CollinearOrDegenerate:
        oss << "Cannot fit circle: selected points are collinear or degenerate.";
        break;
    case FitStatus::InvalidInput:
        oss << "Cannot fit circle: invalid point coordinates.";
        break;
    case FitStatus::Success:
        break;
    }
    statusMessage_ = oss.str();
    return false;
}

void CircleFitterSession::reset() {
    grid_.reset();
    hasFittedCircle_ = false;
    lastResult_ = CircleFitResult{};
    statusIsError_ = false;
    statusMessage_ =
        "Ready: Click grid points to select, press G for best-fit circle, C to clear (Esc to close)";
}

} // namespace geometry
