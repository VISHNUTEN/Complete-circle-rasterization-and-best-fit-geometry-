#include "geometry/CircleRasterizer.h"
#include "geometry/GeometryTypes.h"
#include "geometry/Grid.h"
#include "ui/X11Canvas.h"

#include <X11/Xlib.h>

#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace {
constexpr int kThickPenWidth = 4;
constexpr int kThinPenWidth = 1;
constexpr const char* kHeaderText =
    "Problem 1: Circle Rasterization | Left-click & drag: new circle | Blue: user & nearest pts, Red: min/max bounds";

std::string formatFooterStatus(const geometry::RasterizerSession& session) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);

    if (session.isDragging()) {
        const geometry::Circle& c = session.activeCircle();
        oss << "Dragging... Center=(" << c.center.x << ", " << c.center.y
            << ")  Radius=" << c.radius << "  (Release left button to rasterize)";
        return oss.str();
    }

    if (session.hasFinalResult()) {
        const geometry::RasterizationResult& res = session.lastResult();
        oss << "Center=(" << res.userCircle.center.x << ", " << res.userCircle.center.y
            << ")  R=" << res.userCircle.radius
            << "  Selected=" << res.selectedPoints.size() << " pts";
        if (res.hasSelectedPoints) {
            oss << "  InnerR=" << res.innerRadius << "  OuterR=" << res.outerRadius;
        } else {
            oss << "  (Circle does not intersect any grid Voronoi cell)";
        }
        return oss.str();
    }

    return "Ready: Left-click and drag anywhere on the 20x20 grid to rasterize a circle (Esc to close)";
}

void drawLogicalCircle(ui::X11Canvas& canvas,
                       const geometry::Grid& grid,
                       const geometry::Circle& logicalCircle,
                       geometry::Color color,
                       int lineWidth) {
    if (logicalCircle.radius <= 0.0) {
        return;
    }
    const geometry::Point2D centerPx = grid.logicalToCanvas(logicalCircle.center);
    const double radiusPx = grid.logicalLengthToPixels(logicalCircle.radius);
    canvas.drawCircleOutline(centerPx.x, centerPx.y, radiusPx, color, lineWidth);
}
} // namespace

int main(int argc, char* argv[]) {
    try {
        const int smokeTestMs = ui::parseSmokeTestMs(argc, argv);

        geometry::RasterizerSession session(geometry::constants::kDefaultGridSize);
        ui::X11Canvas canvas(
            "Problem 1: Circle Rasterization (20x20 Grid)",
            geometry::constants::kDefaultWindowWidth,
            geometry::constants::kDefaultWindowHeight);
        session.grid().setViewportSize(canvas.width(), canvas.height());

        ui::EventCallbacks callbacks;
        callbacks.onPaint = [&]() {
            canvas.clear(geometry::colors::kBackground);

            const geometry::Grid& grid = session.grid();
            canvas.drawGridPoints(grid);

            if (session.isDragging()) {
                drawLogicalCircle(
                    canvas, grid, session.activeCircle(), geometry::colors::kCirclePrimary, kThickPenWidth);
            } else if (session.hasFinalResult()) {
                const geometry::RasterizationResult& res = session.lastResult();
                if (res.hasSelectedPoints) {
                    drawLogicalCircle(canvas,
                                      grid,
                                      geometry::Circle{res.userCircle.center, res.innerRadius},
                                      geometry::colors::kCircleBoundary,
                                      kThinPenWidth);
                    drawLogicalCircle(canvas,
                                      grid,
                                      geometry::Circle{res.userCircle.center, res.outerRadius},
                                      geometry::colors::kCircleBoundary,
                                      kThinPenWidth);
                }
                drawLogicalCircle(
                    canvas, grid, res.userCircle, geometry::colors::kCirclePrimary, kThickPenWidth);
            }

            canvas.drawStatusChrome(kHeaderText, formatFooterStatus(session));
        };

        callbacks.onResize = [&](int width, int height) {
            session.grid().setViewportSize(width, height);
            canvas.requestRedraw();
        };

        callbacks.onMouseDown = [&](int x, int y, unsigned int button) {
            if (button == Button1) {
                session.beginDrag(static_cast<double>(x), static_cast<double>(y));
                canvas.requestRedraw();
            }
        };

        callbacks.onMouseMove = [&](int x, int y, unsigned int state) {
            if (session.isDragging() && (state & Button1Mask) != 0U) {
                session.updateDrag(static_cast<double>(x), static_cast<double>(y));
                canvas.requestRedraw();
            }
        };

        callbacks.onMouseUp = [&](int x, int y, unsigned int button) {
            if (button == Button1 && session.isDragging()) {
                session.endDrag(static_cast<double>(x), static_cast<double>(y));
                canvas.requestRedraw();
            }
        };

        callbacks.onKeyPress = [&](KeySym keySym, char) {
            if (keySym == XK_Escape) {
                canvas.close();
            }
        };

        canvas.run(callbacks, smokeTestMs);
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Fatal error (circle_rasterizer): " << ex.what() << '\n';
        return 1;
    }
}
