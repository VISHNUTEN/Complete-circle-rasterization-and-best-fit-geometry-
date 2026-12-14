#include "geometry/EllipseFitter.h"
#include "geometry/LinearAlgebra.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace geometry {

namespace {
constexpr std::size_t kMinPointsForEllipse = 5;
constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = 1.57079632679489661923;
constexpr double kDuplicateRelTol = 1e-11;
constexpr double kCollinearEigRatioTol = 1e-11;
constexpr double kScatterRankTol = 1e-10;
constexpr double kNullSpaceTol = 1e-11;
constexpr double kMaxSemiAxisToSpanRatio = 1e4;
constexpr double kMinSemiAxisToSpanRatio = 1e-8;

double normalizeHalfPiAngle(double angleRad) noexcept {
    while (angleRad <= -kHalfPi) {
        angleRad += kPi;
    }
    while (angleRad > kHalfPi) {
        angleRad -= kPi;
    }
    // Avoid returning -0.0
    if (std::fabs(angleRad) < 1e-15) {
        return 0.0;
    }
    return angleRad;
}
} // namespace

EllipseFitResult EllipseFitter::fit(const std::vector<Point2D>& points) {
    EllipseFitResult result{};
    result.pointCount = points.size();

    if (points.size() < kMinPointsForEllipse) {
        result.status = FitStatus::InsufficientPoints;
        return result;
    }

    double minX = std::numeric_limits<double>::infinity();
    double maxX = -std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity();
    double maxY = -std::numeric_limits<double>::infinity();
    double sumX = 0.0;
    double sumY = 0.0;

    for (const Point2D& pt : points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
            result.status = FitStatus::InvalidInput;
            return result;
        }
        minX = std::min(minX, pt.x);
        maxX = std::max(maxX, pt.x);
        minY = std::min(minY, pt.y);
        maxY = std::max(maxY, pt.y);
        sumX += pt.x;
        sumY += pt.y;
    }

    const double diagSpan = std::hypot(maxX - minX, maxY - minY);
    if (!std::isfinite(diagSpan) || diagSpan <= 1e-18) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    // Require at least 5 geometrically distinct points.
    const double dupDistSqTol = (kDuplicateRelTol * diagSpan) * (kDuplicateRelTol * diagSpan);
    std::vector<Point2D> uniquePoints;
    uniquePoints.reserve(points.size());
    for (const Point2D& pt : points) {
        bool isDuplicate = false;
        for (const Point2D& existing : uniquePoints) {
            if (pt.squaredDistanceTo(existing) <= dupDistSqTol) {
                isDuplicate = true;
                break;
            }
        }
        if (!isDuplicate) {
            uniquePoints.push_back(pt);
        }
    }
    if (uniquePoints.size() < kMinPointsForEllipse) {
        result.status = FitStatus::InsufficientPoints;
        return result;
    }

    const double invN = 1.0 / static_cast<double>(points.size());
    const double meanX = sumX * invN;
    const double meanY = sumY * invN;

    // 2D PCA whitening: decouples translation, extreme scales, and extreme aspect ratios.
    double covXX = 0.0;
    double covXY = 0.0;
    double covYY = 0.0;
    for (const Point2D& pt : points) {
        const double dx = pt.x - meanX;
        const double dy = pt.y - meanY;
        covXX += dx * dx;
        covXY += dx * dy;
        covYY += dy * dy;
    }

    std::vector<double> eigVals2;
    std::vector<std::vector<double>> eigVecs2;
    if (!linalg::jacobiEigenSymmetric({{covXX, covXY}, {covXY, covYY}}, eigVals2, eigVecs2)) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const double lambdaMinor = eigVals2[0];
    const double lambdaMajor = eigVals2[1];
    if (lambdaMajor <= 0.0 || lambdaMinor <= kCollinearEigRatioTol * lambdaMajor) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const Point2D axisMajor{eigVecs2[0][1], eigVecs2[1][1]};
    const Point2D axisMinor{eigVecs2[0][0], eigVecs2[1][0]};
    const double scaleMajor = std::sqrt(lambdaMajor * invN);
    const double scaleMinor = std::sqrt(lambdaMinor * invN);
    if (scaleMajor <= 0.0 || scaleMinor <= 0.0 || !std::isfinite(scaleMajor) ||
        !std::isfinite(scaleMinor)) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    // Build scatter matrices S1 = D1^T D1, S2 = D1^T D2, S3 = D2^T D2 in whitened coordinates.
    std::vector<std::vector<double>> s1(3, std::vector<double>(3, 0.0));
    std::vector<std::vector<double>> s2(3, std::vector<double>(3, 0.0));
    std::vector<std::vector<double>> s3(3, std::vector<double>(3, 0.0));

    for (const Point2D& pt : points) {
        const double dx = pt.x - meanX;
        const double dy = pt.y - meanY;
        const double u = (axisMajor.x * dx + axisMajor.y * dy) / scaleMajor;
        const double v = (axisMinor.x * dx + axisMinor.y * dy) / scaleMinor;

        const double d1[3] = {u * u, u * v, v * v};
        const double d2[3] = {u, v, 1.0};

        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                s1[r][c] += d1[r] * d1[c];
                s2[r][c] += d1[r] * d2[c];
                s3[r][c] += d2[r] * d2[c];
            }
        }
    }

    // Solve S3 * T = -S2^T column-by-column using Gaussian elimination.
    std::vector<std::vector<double>> tMat(3, std::vector<double>(3, 0.0));
    for (int col = 0; col < 3; ++col) {
        std::vector<double> rhs(3, 0.0);
        for (int row = 0; row < 3; ++row) {
            rhs[row] = -s2[col][row];
        }
        std::vector<double> solCol;
        if (!linalg::solveLinearSystem(s3, rhs, solCol)) {
            result.status = FitStatus::CollinearOrDegenerate;
            return result;
        }
        for (int row = 0; row < 3; ++row) {
            tMat[row][col] = solCol[row];
        }
    }

    // Reduced 3x3 symmetric scatter matrix M0 = S1 + S2 * T.
    std::vector<std::vector<double>> m0(3, std::vector<double>(3, 0.0));
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            double sum = s1[r][c];
            for (int k = 0; k < 3; ++k) {
                sum += s2[r][k] * tMat[k][c];
            }
            m0[r][c] = sum;
        }
    }
    for (int r = 0; r < 3; ++r) {
        for (int c = r + 1; c < 3; ++c) {
            const double sym = 0.5 * (m0[r][c] + m0[c][r]);
            m0[r][c] = sym;
            m0[c][r] = sym;
        }
    }

    std::vector<double> mEigVals;
    std::vector<std::vector<double>> mEigVecs;
    if (!linalg::jacobiEigenSymmetric(m0, mEigVals, mEigVecs)) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    // Reject if the quadratic scatter lacks rank >= 2 (e.g. pencil of degenerate line pairs).
    if (mEigVals[2] <= 1e-14 || mEigVals[1] <= kScatterRankTol * mEigVals[2]) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    std::vector<double> a1(3, 0.0);
    if (mEigVals[0] <= kNullSpaceTol * mEigVals[2]) {
        // Exact zero-noise conic: unique null vector of M0.
        for (int r = 0; r < 3; ++r) {
            a1[r] = mEigVecs[r][0];
        }
        const double conicDet = 4.0 * a1[0] * a1[2] - a1[1] * a1[1];
        const double normSq = a1[0] * a1[0] + a1[1] * a1[1] + a1[2] * a1[2];
        if (conicDet <= 1e-10 * normSq) {
            // Exact conic passing through these points is a hyperbola, parabola, or line pair.
            result.status = FitStatus::CollinearOrDegenerate;
            return result;
        }
        const double invSqrtDet = 1.0 / std::sqrt(conicDet);
        for (double& val : a1) {
            val *= invSqrtDet;
        }
    } else {
        // Positive-definite M0: reduce M0 * a1 = lambda * C1 * a1 to symmetric eigenproblem K * y = mu * y.
        // K = W^T * C1 * W, where W = Q * Sigma^(-1/2) and C1 = [[0,0,2],[0,-1,0],[2,0,0]].
        double w[3][3]{};
        for (int c = 0; c < 3; ++c) {
            const double invSqrtEig = 1.0 / std::sqrt(mEigVals[c]);
            for (int r = 0; r < 3; ++r) {
                w[r][c] = mEigVecs[r][c] * invSqrtEig;
            }
        }

        std::vector<std::vector<double>> kMat(3, std::vector<double>(3, 0.0));
        for (int i = 0; i < 3; ++i) {
            for (int j = i; j < 3; ++j) {
                const double val =
                    2.0 * (w[0][i] * w[2][j] + w[2][i] * w[0][j]) - w[1][i] * w[1][j];
                kMat[i][j] = val;
                kMat[j][i] = val;
            }
        }

        std::vector<double> kEigVals;
        std::vector<std::vector<double>> kEigVecs;
        if (!linalg::jacobiEigenSymmetric(kMat, kEigVals, kEigVecs) || kEigVals[2] <= 1e-14) {
            result.status = FitStatus::CollinearOrDegenerate;
            return result;
        }

        for (int r = 0; r < 3; ++r) {
            a1[r] = w[r][0] * kEigVecs[0][2] + w[r][1] * kEigVecs[1][2] + w[r][2] * kEigVecs[2][2];
        }

        const double conicDet = 4.0 * a1[0] * a1[2] - a1[1] * a1[1];
        if (!std::isfinite(conicDet) || conicDet <= 1e-14) {
            result.status = FitStatus::CollinearOrDegenerate;
            return result;
        }
        const double invSqrtDet = 1.0 / std::sqrt(conicDet);
        for (double& val : a1) {
            val *= invSqrtDet;
        }
    }

    // Linear coefficients a2 = T * a1 in whitened coordinates.
    double a2[3]{};
    for (int r = 0; r < 3; ++r) {
        a2[r] = tMat[r][0] * a1[0] + tMat[r][1] * a1[1] + tMat[r][2] * a1[2];
    }

    // Transform conic Q_w back to centroid-shifted coordinates (dx, dy): Q_c = P^T * Q_w * P.
    const double qw[3][3] = {
        {a1[0],       0.5 * a1[1], 0.5 * a2[0]},
        {0.5 * a1[1], a1[2],       0.5 * a2[1]},
        {0.5 * a2[0], 0.5 * a2[1], a2[2]}
    };
    const double pMat[3][3] = {
        {axisMajor.x / scaleMajor, axisMajor.y / scaleMajor, 0.0},
        {axisMinor.x / scaleMinor, axisMinor.y / scaleMinor, 0.0},
        {0.0,                      0.0,                      1.0}
    };

    double temp[3][3]{};
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            for (int k = 0; k < 3; ++k) {
                temp[r][c] += qw[r][k] * pMat[k][c];
            }
        }
    }
    double qc[3][3]{};
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            for (int k = 0; k < 3; ++k) {
                qc[r][c] += pMat[k][r] * temp[k][c];
            }
        }
    }

    double ca = qc[0][0];
    double cb = 2.0 * qc[0][1];
    double cc = qc[1][1];
    double cd = 2.0 * qc[0][2];
    double ce = 2.0 * qc[1][2];
    double cf = qc[2][2];

    const double discConic = 4.0 * ca * cc - cb * cb;
    if (!std::isfinite(discConic) || discConic <= 0.0) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    if (ca < 0.0) {
        ca = -ca;
        cb = -cb;
        cc = -cc;
        cd = -cd;
        ce = -ce;
        cf = -cf;
    }

    const double uc = (cb * ce - 2.0 * cc * cd) / discConic;
    const double vc = (cb * cd - 2.0 * ca * ce) / discConic;
    if (!std::isfinite(uc) || !std::isfinite(vc)) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const double fCenter = ca * uc * uc + cb * uc * vc + cc * vc * vc + cd * uc + ce * vc + cf;
    const double fScale = std::max(1e-300, std::fabs(cf) + (ca + cc) * diagSpan * diagSpan);
    if (!std::isfinite(fCenter) || -fCenter <= 1e-14 * fScale) {
        // Imaginary or point ellipse.
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const double quadDiff = ca - cc;
    const double eigDiff = std::hypot(quadDiff, cb);
    const double eigMax = 0.5 * (ca + cc + eigDiff);
    const double eigMin = (eigMax > 0.0) ? std::min(eigMax, discConic / (4.0 * eigMax)) : 0.0;
    if (eigMin <= 0.0 || eigMax <= 0.0 || !std::isfinite(eigMin) || !std::isfinite(eigMax)) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    const double semiMajor = std::sqrt(-fCenter / eigMin);
    const double semiMinor = std::sqrt(-fCenter / eigMax);
    if (!std::isfinite(semiMajor) || !std::isfinite(semiMinor) || semiMinor <= 0.0 ||
        semiMajor > kMaxSemiAxisToSpanRatio * diagSpan ||
        semiMinor < kMinSemiAxisToSpanRatio * diagSpan) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    double angleRad = 0.0;
    if (eigDiff > 1e-13 * (ca + cc)) {
        double vx = 0.0;
        double vy = 0.0;
        if (ca <= cc) {
            vx = cc - eigMin;
            vy = -0.5 * cb;
        } else {
            vx = -0.5 * cb;
            vy = ca - eigMin;
        }
        angleRad = normalizeHalfPiAngle(std::atan2(vy, vx));
    }

    if (!std::isfinite(angleRad)) {
        result.status = FitStatus::CollinearOrDegenerate;
        return result;
    }

    // Compute RMS first-order geometric (Sampson) error in centered coordinates.
    double sumSqSampson = 0.0;
    for (const Point2D& pt : points) {
        const double dx = pt.x - meanX;
        const double dy = pt.y - meanY;
        const double alg = ca * dx * dx + cb * dx * dy + cc * dy * dy + cd * dx + ce * dy + cf;
        const double gx = 2.0 * ca * dx + cb * dy + cd;
        const double gy = cb * dx + 2.0 * cc * dy + ce;
        const double gradNorm = std::hypot(gx, gy);
        if (gradNorm > 0.0) {
            const double d = alg / gradNorm;
            sumSqSampson += d * d;
        }
    }

    result.status = FitStatus::Success;
    result.ellipse = Ellipse{
        Point2D{meanX + uc, meanY + vc},
        semiMajor,
        semiMinor,
        angleRad
    };
    result.rmsError = std::sqrt(sumSqSampson * invN);
    return result;
}

} // namespace geometry
