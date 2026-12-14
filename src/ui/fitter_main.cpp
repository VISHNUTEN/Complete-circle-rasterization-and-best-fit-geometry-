#include "geometry/CircleFitter.h"
#include "geometry/EllipseFitter.h"
#include "geometry/GeometryTypes.h"
#include "geometry/Grid.h"
#include "ui/X11Canvas.h"

#include <X11/Xlib.h>
#include <X11/keysym.h>

#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace {
constexpr int kFittedShapePenWidth = 3;
constexpr double kRadToDeg = 57.2957795130823208768;
constexpr const char* kHeaderText =
    "Problem 2 (+ Extra Credit): Click points to toggle, G: Best-fit circle, E: Best-fit ellipse, C: Clear";

enum class ActiveShape {
    NoShape,
    Circle,
    Ellipse
};

std::string formatEllipseError(const geometry::EllipseFitResult& res, std::size_t selectedCount) {
    std::ostringstream oss;
    switch (res.status) {
    case geometry::FitStatus::InsufficientPoints:
        oss << "Cannot fit ellipse: select at least 5 distinct points (currently "
            << selectedCount << " selected).";
        break;
    case geometry::FitStatus::CollinearOrDegenerate:
        oss << "Cannot fit ellipse: selected points are collinear or do not define a valid ellipse.";
        break;
    case geometry::FitStatus::InvalidInput:
        oss << "Cannot fit ellipse: invalid point coordinates.";
        break;
    default:
        break;
    }
    return oss.str();
}
} // namespace

int main(int argc, char* argv[]) {
    try {
        const int smokeTestMs = ui::parseSmokeTestMs(argc, argv);

        geometry::CircleFitterSession circleSession(geometry::constants::kDefaultGridSize);
        geometry::EllipseFitResult lastEllipseResult{};
        ActiveShape activeShape = ActiveShape::NoShape;
        bool useCustomStatus = false;
        bool customStatusIsError = false;
        std::string customStatusMessage;

        ui::X11Canvas canvas(
            "Problem 2: Best-Fit Circle & Ellipse (20x20 Grid)",
            geometry::constants::kDefaultWindowWidth,
            geometry::constants::kDefaultWindowHeight);
        circleSession.grid().setViewportSize(canvas.width(), canvas.height());

        ui::EventCallbacks callbacks;
        callbacks.onPaint = [&]() {
            canvas.clear(geometry::colors::kBackground);

            const geometry::Grid& grid = circleSession.grid();
            canvas.drawGridPoints(grid);

            if (activeShape == ActiveShape::Circle && circleSession.hasFittedCircle()) {
                const geometry::Circle& fitted = circleSession.lastFitResult().circle;
                const geometry::Point2D centerPx = grid.logicalToCanvas(fitted.center);
                const double radiusPx = grid.logicalLengthToPixels(fitted.radius);
                canvas.drawCircleOutline(
                    centerPx.x, centerPx.y, radiusPx, geometry::colors::kCirclePrimary, kFittedShapePenWidth);
            } else if (activeShape == ActiveShape::Ellipse && lastEllipseResult.ok()) {
                const geometry::Ellipse& fitted = lastEllipseResult.ellipse;
                const geometry::Point2D centerPx = grid.logicalToCanvas(fitted.center);
                const double semiMajorPx = grid.logicalLengthToPixels(fitted.semiMajor);
                const double semiMinorPx = grid.logicalLengthToPixels(fitted.semiMinor);
                canvas.drawEllipseOutline(centerPx.x,
                                          centerPx.y,
                                          semiMajorPx,
                                          semiMinorPx,
                                          fitted.angleRad,
                                          geometry::colors::kEllipsePrimary,
                                          kFittedShapePenWidth);
            }

            const std::string& footerText =
                useCustomStatus ? customStatusMessage : circleSession.statusMessage();
            const bool footerError =
                useCustomStatus ? customStatusIsError : circleSession.statusIsError();
            canvas.drawStatusChrome(kHeaderText, footerText, footerError);
        };

        callbacks.onResize = [&](int width, int height) {
            circleSession.grid().setViewportSize(width, height);
            canvas.requestRedraw();
        };

        callbacks.onMouseDown = [&](int x, int y, unsigned int button) {
            if (button == Button1) {
                if (circleSession.toggleAtPixel(static_cast<double>(x), static_cast<double>(y))) {
                    activeShape = ActiveShape::NoShape;
                    useCustomStatus = false;
                    canvas.requestRedraw();
                }
            }
        };

        callbacks.onMouseMove = [&](int, int, unsigned int) {};
        callbacks.onMouseUp = [&](int, int, unsigned int) {};

        callbacks.onKeyPress = [&](KeySym keySym, char) {
            if (keySym == XK_Escape) {
                canvas.close();
            } else if (keySym == XK_g || keySym == XK_G) {
                useCustomStatus = false;
                activeShape =
                    circleSession.generateBestFitCircle() ? ActiveShape::Circle : ActiveShape::NoShape;
                canvas.requestRedraw();
            } else if (keySym == XK_e || keySym == XK_E) {
                const auto selectedPts = circleSession.grid().selectedPoints();
                lastEllipseResult = geometry::EllipseFitter::fit(selectedPts);
                useCustomStatus = true;

                if (lastEllipseResult.ok()) {
                    activeShape = ActiveShape::Ellipse;
                    customStatusIsError = false;
                    const geometry::Ellipse& e = lastEllipseResult.ellipse;
                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(2)
                        << "Best-fit ellipse (" << lastEllipseResult.pointCount << " pts): Center=("
                        << e.center.x << ", " << e.center.y
                        << ")  a=" << e.semiMajor << "  b=" << e.semiMinor
                        << "  angle=" << (e.angleRad * kRadToDeg) << " deg"
                        << "  RMS=" << std::setprecision(4) << lastEllipseResult.rmsError;
                    customStatusMessage = oss.str();
                } else {
                    activeShape = ActiveShape::NoShape;
                    customStatusIsError = true;
                    customStatusMessage = formatEllipseError(lastEllipseResult, selectedPts.size());
                }
                canvas.requestRedraw();
            } else if (keySym == XK_c || keySym == XK_C) {
                circleSession.reset();
                lastEllipseResult = geometry::EllipseFitResult{};
                activeShape = ActiveShape::NoShape;
                useCustomStatus = false;
                canvas.requestRedraw();
            }
        };

        canvas.run(callbacks, smokeTestMs);
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Fatal error (best_fit_geometry): " << ex.what() << '\n';
        return 1;
    }
}
