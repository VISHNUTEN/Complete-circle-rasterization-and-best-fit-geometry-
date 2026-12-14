#include "ui/X11Canvas.h"

#include <X11/Xutil.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <sys/select.h>
#include <vector>

namespace ui {

namespace {
constexpr int kMinWindowWidth = 360;
constexpr int kMinWindowHeight = 380;
constexpr int kEllipseSegments = 180;
constexpr double kTwoPi = 6.28318530717958647692;
} // namespace

X11Canvas::X11Canvas(const std::string& title, int initialWidth, int initialHeight)
    : width_(std::max(kMinWindowWidth, initialWidth)),
      height_(std::max(kMinWindowHeight, initialHeight)) {
    display_ = XOpenDisplay(nullptr);
    if (display_ == nullptr) {
        throw std::runtime_error(
            "Unable to open X11 display. Ensure DISPLAY is set and an X server is running.");
    }

    screen_ = DefaultScreen(display_);
    const Window rootWindow = RootWindow(display_, screen_);
    const unsigned long whitePixel = WhitePixel(display_, screen_);

    window_ = XCreateSimpleWindow(
        display_,
        rootWindow,
        0,
        0,
        static_cast<unsigned int>(width_),
        static_cast<unsigned int>(height_),
        1,
        BlackPixel(display_, screen_),
        whitePixel);

    XStoreName(display_, window_, title.c_str());

    // Enforce reasonable minimum dimensions so the 20x20 grid always remains legible.
    XSizeHints sizeHints{};
    sizeHints.flags = PMinSize;
    sizeHints.min_width = kMinWindowWidth;
    sizeHints.min_height = kMinWindowHeight;
    XSetWMNormalHints(display_, window_, &sizeHints);

    wmDeleteMessage_ = XInternAtom(display_, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(display_, window_, &wmDeleteMessage_, 1);

    XSelectInput(display_,
                 window_,
                 ExposureMask | StructureNotifyMask | ButtonPressMask | ButtonReleaseMask |
                     PointerMotionMask | KeyPressMask);

    XGCValues gcValues{};
    gcValues.graphics_exposures = False;
    gc_ = XCreateGC(display_, window_, GCGraphicsExposures, &gcValues);
    if (gc_ == nullptr) {
        XDestroyWindow(display_, window_);
        XCloseDisplay(display_);
        throw std::runtime_error("Failed to create X11 graphics context.");
    }

    recreateBackBuffer(width_, height_);
    XMapWindow(display_, window_);
    XFlush(display_);
}

X11Canvas::~X11Canvas() {
    if (display_ != nullptr) {
        if (backBuffer_ != 0) {
            XFreePixmap(display_, backBuffer_);
            backBuffer_ = 0;
        }
        if (gc_ != nullptr) {
            XFreeGC(display_, gc_);
            gc_ = nullptr;
        }
        if (window_ != 0) {
            XDestroyWindow(display_, window_);
            window_ = 0;
        }
        XCloseDisplay(display_);
        display_ = nullptr;
    }
}

void X11Canvas::recreateBackBuffer(int width, int height) {
    if (backBuffer_ != 0) {
        XFreePixmap(display_, backBuffer_);
        backBuffer_ = 0;
    }
    const unsigned int safeWidth = static_cast<unsigned int>(std::max(1, width));
    const unsigned int safeHeight = static_cast<unsigned int>(std::max(1, height));
    backBuffer_ = XCreatePixmap(
        display_,
        window_,
        safeWidth,
        safeHeight,
        static_cast<unsigned int>(DefaultDepth(display_, screen_)));
}

unsigned long X11Canvas::resolveColor(geometry::Color color) {
    const std::uint32_t key = color.packedRgb();
    const auto it = colorCache_.find(key);
    if (it != colorCache_.end()) {
        return it->second;
    }

    XColor xColor{};
    xColor.red = static_cast<unsigned short>(color.r) * 257U;
    xColor.green = static_cast<unsigned short>(color.g) * 257U;
    xColor.blue = static_cast<unsigned short>(color.b) * 257U;
    xColor.flags = DoRed | DoGreen | DoBlue;

    const Colormap colormap = DefaultColormap(display_, screen_);
    if (XAllocColor(display_, colormap, &xColor) != 0) {
        colorCache_[key] = xColor.pixel;
        return xColor.pixel;
    }

    return BlackPixel(display_, screen_);
}

void X11Canvas::configureLineAttributes(int lineWidth) {
    const unsigned int clampedWidth = static_cast<unsigned int>(std::max(1, lineWidth));
    XSetLineAttributes(display_, gc_, clampedWidth, LineSolid, CapRound, JoinRound);
}

void X11Canvas::clear(geometry::Color color) {
    XSetForeground(display_, gc_, resolveColor(color));
    XFillRectangle(display_,
                   backBuffer_,
                   gc_,
                   0,
                   0,
                   static_cast<unsigned int>(width_),
                   static_cast<unsigned int>(height_));
}

void X11Canvas::drawLine(int x1, int y1, int x2, int y2, geometry::Color color, int lineWidth) {
    XSetForeground(display_, gc_, resolveColor(color));
    configureLineAttributes(lineWidth);
    XDrawLine(display_, backBuffer_, gc_, x1, y1, x2, y2);
}

void X11Canvas::drawFilledCircle(double cx, double cy, double radiusPx, geometry::Color color) {
    if (radiusPx <= 0.0) {
        return;
    }
    XSetForeground(display_, gc_, resolveColor(color));
    const int topLeftX = static_cast<int>(std::lround(cx - radiusPx));
    const int topLeftY = static_cast<int>(std::lround(cy - radiusPx));
    const unsigned int diameter =
        static_cast<unsigned int>(std::max(1L, std::lround(2.0 * radiusPx)));
    XFillArc(display_, backBuffer_, gc_, topLeftX, topLeftY, diameter, diameter, 0, 360 * 64);
}

void X11Canvas::drawCircleOutline(double cx,
                                  double cy,
                                  double radiusPx,
                                  geometry::Color color,
                                  int lineWidth) {
    if (radiusPx <= 0.0 || !std::isfinite(radiusPx) || !std::isfinite(cx) || !std::isfinite(cy)) {
        return;
    }
    XSetForeground(display_, gc_, resolveColor(color));
    configureLineAttributes(lineWidth);

    // X11 protocol uses 16-bit signed positions and unsigned dimensions; guard against overflow.
    constexpr double kSafeX11Bound = 8000.0;
    if (radiusPx <= kSafeX11Bound && std::fabs(cx) <= kSafeX11Bound &&
        std::fabs(cy) <= kSafeX11Bound) {
        const int topLeftX = static_cast<int>(std::lround(cx - radiusPx));
        const int topLeftY = static_cast<int>(std::lround(cy - radiusPx));
        const unsigned int diameter =
            static_cast<unsigned int>(std::max(1L, std::lround(2.0 * radiusPx)));
        XDrawArc(display_, backBuffer_, gc_, topLeftX, topLeftY, diameter, diameter, 0, 360 * 64);
        return;
    }

    // For very large circles (e.g. near-collinear fits), draw visible chord segments safely.
    constexpr int kLargeSegments = 720;
    const double pad = static_cast<double>(lineWidth) + 4.0;
    for (int i = 0; i < kLargeSegments; ++i) {
        const double t0 = (kTwoPi * static_cast<double>(i)) / static_cast<double>(kLargeSegments);
        const double t1 = (kTwoPi * static_cast<double>(i + 1)) / static_cast<double>(kLargeSegments);
        const double x0 = cx + radiusPx * std::cos(t0);
        const double y0 = cy + radiusPx * std::sin(t0);
        const double x1 = cx + radiusPx * std::cos(t1);
        const double y1 = cy + radiusPx * std::sin(t1);

        if ((x0 >= -pad && x0 <= width_ + pad && y0 >= -pad && y0 <= height_ + pad) ||
            (x1 >= -pad && x1 <= width_ + pad && y1 >= -pad && y1 <= height_ + pad)) {
            XDrawLine(display_,
                      backBuffer_,
                      gc_,
                      static_cast<int>(std::clamp(std::lround(x0), -16000L, 16000L)),
                      static_cast<int>(std::clamp(std::lround(y0), -16000L, 16000L)),
                      static_cast<int>(std::clamp(std::lround(x1), -16000L, 16000L)),
                      static_cast<int>(std::clamp(std::lround(y1), -16000L, 16000L)));
        }
    }
}

void X11Canvas::drawEllipseOutline(double cx,
                                   double cy,
                                   double semiMajorPx,
                                   double semiMinorPx,
                                   double angleRad,
                                   geometry::Color color,
                                   int lineWidth) {
    if (semiMajorPx <= 0.0 || semiMinorPx <= 0.0) {
        return;
    }
    XSetForeground(display_, gc_, resolveColor(color));
    configureLineAttributes(lineWidth);

    const double cosTheta = std::cos(angleRad);
    const double sinTheta = std::sin(angleRad);

    std::vector<XPoint> points;
    points.reserve(static_cast<std::size_t>(kEllipseSegments + 1));

    for (int i = 0; i <= kEllipseSegments; ++i) {
        const double t = (kTwoPi * static_cast<double>(i)) / static_cast<double>(kEllipseSegments);
        const double localX = semiMajorPx * std::cos(t);
        const double localY = semiMinorPx * std::sin(t);
        const double px = cx + localX * cosTheta - localY * sinTheta;
        const double py = cy + localX * sinTheta + localY * cosTheta;

        XPoint pt{};
        pt.x = static_cast<short>(std::clamp(std::lround(px), -32000L, 32000L));
        pt.y = static_cast<short>(std::clamp(std::lround(py), -32000L, 32000L));
        points.push_back(pt);
    }

    XDrawLines(display_,
               backBuffer_,
               gc_,
               points.data(),
               static_cast<int>(points.size()),
               CoordModeOrigin);
}

void X11Canvas::drawText(int x, int y, const std::string& text, geometry::Color color) {
    if (text.empty()) {
        return;
    }
    XSetForeground(display_, gc_, resolveColor(color));
    XDrawString(display_,
                backBuffer_,
                gc_,
                x,
                y,
                text.c_str(),
                static_cast<int>(text.size()));
}

void X11Canvas::drawGridPoints(const geometry::Grid& grid) {
    const double dotRadius = grid.pointRadiusPixels();
    const int n = grid.size();
    for (int row = 0; row < n; ++row) {
        for (int col = 0; col < n; ++col) {
            const geometry::Point2D center = grid.logicalToCanvas(
                geometry::Point2D{static_cast<double>(col), static_cast<double>(row)});
            const geometry::Color dotColor =
                grid.isSelected(col, row) ? geometry::colors::kGridActive
                                          : geometry::colors::kGridInactive;
            drawFilledCircle(center.x, center.y, dotRadius, dotColor);
        }
    }
}

void X11Canvas::drawStatusChrome(const std::string& headerText,
                                 const std::string& footerText,
                                 bool footerIsError) {
    constexpr int kTextMarginX = 16;
    constexpr int kHeaderTextY = 22;
    constexpr int kHeaderRuleY = 32;
    constexpr int kFooterRuleOffsetFromBottom = 34;
    constexpr int kFooterTextOffsetFromBottom = 14;

    drawText(kTextMarginX, kHeaderTextY, headerText, geometry::colors::kTextPrimary);
    drawLine(0, kHeaderRuleY, width_, kHeaderRuleY, geometry::colors::kHeaderRule, 1);

    const int footerRuleY = std::max(kHeaderRuleY + 1, height_ - kFooterRuleOffsetFromBottom);
    const int footerTextY = std::max(kHeaderRuleY + 14, height_ - kFooterTextOffsetFromBottom);
    drawLine(0, footerRuleY, width_, footerRuleY, geometry::colors::kHeaderRule, 1);
    drawText(kTextMarginX,
             footerTextY,
             footerText,
             footerIsError ? geometry::colors::kTextError : geometry::colors::kTextMuted);
}

void X11Canvas::present() {
    XCopyArea(display_,
              backBuffer_,
              window_,
              gc_,
              0,
              0,
              static_cast<unsigned int>(width_),
              static_cast<unsigned int>(height_),
              0,
              0);
    XFlush(display_);
}

void X11Canvas::renderFrame(const EventCallbacks& callbacks) {
    if (callbacks.onPaint) {
        callbacks.onPaint();
    } else {
        clear(geometry::colors::kBackground);
    }
    present();
    needsRedraw_ = false;
}

void X11Canvas::run(const EventCallbacks& callbacks, int smokeTestMs) {
    running_ = true;
    needsRedraw_ = true;

    const auto startTime = std::chrono::steady_clock::now();
    const int x11Fd = ConnectionNumber(display_);

    auto processEvent = [&](XEvent& event) {
        switch (event.type) {
        case Expose:
            if (event.xexpose.count == 0) {
                needsRedraw_ = true;
            }
            break;

        case ConfigureNotify: {
            const int newWidth = std::max(1, event.xconfigure.width);
            const int newHeight = std::max(1, event.xconfigure.height);
            if (newWidth != width_ || newHeight != height_) {
                width_ = newWidth;
                height_ = newHeight;
                recreateBackBuffer(width_, height_);
                if (callbacks.onResize) {
                    callbacks.onResize(width_, height_);
                }
                needsRedraw_ = true;
            }
            break;
        }

        case ButtonPress:
            if (callbacks.onMouseDown) {
                callbacks.onMouseDown(event.xbutton.x, event.xbutton.y, event.xbutton.button);
            }
            break;

        case MotionNotify:
            // Coalesce queued motion events so dragging stays responsive.
            while (XCheckTypedWindowEvent(display_, window_, MotionNotify, &event)) {
            }
            if (callbacks.onMouseMove) {
                callbacks.onMouseMove(event.xmotion.x, event.xmotion.y, event.xmotion.state);
            }
            break;

        case ButtonRelease:
            if (callbacks.onMouseUp) {
                callbacks.onMouseUp(event.xbutton.x, event.xbutton.y, event.xbutton.button);
            }
            break;

        case KeyPress: {
            char buffer[8] = {};
            KeySym keySym = NoSymbol;
            const int len = XLookupString(&event.xkey, buffer, sizeof(buffer) - 1, &keySym, nullptr);
            const char asciiChar = (len > 0) ? buffer[0] : '\0';
            if (callbacks.onKeyPress) {
                callbacks.onKeyPress(keySym, asciiChar);
            }
            break;
        }

        case ClientMessage:
            if (static_cast<Atom>(event.xclient.data.l[0]) == wmDeleteMessage_) {
                running_ = false;
            }
            break;

        default:
            break;
        }
    };

    while (running_) {
        if (smokeTestMs > 0) {
            const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - startTime);
            if (elapsed.count() >= smokeTestMs) {
                running_ = false;
                break;
            }
        }

        while (XPending(display_) > 0) {
            XEvent event{};
            XNextEvent(display_, &event);
            processEvent(event);
        }

        if (needsRedraw_ && running_) {
            renderFrame(callbacks);
        }

        if (!running_) {
            break;
        }

        if (smokeTestMs > 0) {
            const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - startTime);
            const long remainingMs = std::max(1L, static_cast<long>(smokeTestMs) - elapsed.count());
            const long waitMs = std::min(50L, remainingMs);

            fd_set readFds{};
            FD_ZERO(&readFds);
            FD_SET(x11Fd, &readFds);

            timeval tv{};
            tv.tv_sec = waitMs / 1000L;
            tv.tv_usec = (waitMs % 1000L) * 1000L;
            select(x11Fd + 1, &readFds, nullptr, nullptr, &tv);
        } else {
            XEvent event{};
            XNextEvent(display_, &event);
            processEvent(event);
        }
    }
}

int parseSmokeTestMs(int argc, char* argv[]) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--smoke-test-ms") {
            try {
                return std::max(0, std::stoi(argv[i + 1]));
            } catch (...) {
                return 0;
            }
        }
    }
    return 0;
}

} // namespace ui
