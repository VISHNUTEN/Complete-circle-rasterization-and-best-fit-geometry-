#pragma once

#include "geometry/GeometryTypes.h"
#include "geometry/Grid.h"

#include <X11/Xlib.h>
#include <X11/keysym.h>

#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>

namespace ui {

/**
 * @brief Event callbacks invoked by X11Canvas::run().
 */
struct EventCallbacks {
    std::function<void()> onPaint;
    std::function<void(int width, int height)> onResize;
    std::function<void(int x, int y, unsigned int button)> onMouseDown;
    std::function<void(int x, int y, unsigned int state)> onMouseMove;
    std::function<void(int x, int y, unsigned int button)> onMouseUp;
    std::function<void(KeySym keySym, char asciiChar)> onKeyPress;
};

/**
 * @brief RAII wrapper for a resizable, double-buffered native X11 window.
 *
 * All drawing operations target an off-screen Pixmap created via XCreatePixmap
 * and are blitted atomically to the visible Window using XCopyArea inside present().
 */
class X11Canvas {
public:
    X11Canvas(const std::string& title, int initialWidth, int initialHeight);
    ~X11Canvas();

    X11Canvas(const X11Canvas&) = delete;
    X11Canvas& operator=(const X11Canvas&) = delete;
    X11Canvas(X11Canvas&&) = delete;
    X11Canvas& operator=(X11Canvas&&) = delete;

    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }

    /**
     * @brief Requests a repaint on the next loop iteration (or immediately via callback).
     */
    void requestRedraw() noexcept { needsRedraw_ = true; }

    /**
     * @brief Signals the event loop to exit cleanly.
     */
    void close() noexcept { running_ = false; }

    /**
     * @brief Runs the X11 event loop. If smokeTestMs > 0, exits cleanly after that duration.
     */
    void run(const EventCallbacks& callbacks, int smokeTestMs = 0);

    // Drawing primitives targeting the off-screen back buffer.
    void clear(geometry::Color color);
    void drawLine(int x1, int y1, int x2, int y2, geometry::Color color, int lineWidth = 1);
    void drawFilledCircle(double cx, double cy, double radiusPx, geometry::Color color);
    void drawCircleOutline(double cx, double cy, double radiusPx, geometry::Color color, int lineWidth = 1);
    void drawEllipseOutline(double cx,
                            double cy,
                            double semiMajorPx,
                            double semiMinorPx,
                            double angleRad,
                            geometry::Color color,
                            int lineWidth = 1);
    void drawText(int x, int y, const std::string& text, geometry::Color color);

    /**
     * @brief Renders the 20x20 grid points using Grid's current viewport transform.
     */
    void drawGridPoints(const geometry::Grid& grid);

    /**
     * @brief Draws a clean top header and bottom status footer bar.
     */
    void drawStatusChrome(const std::string& headerText,
                          const std::string& footerText,
                          bool footerIsError = false);

    /**
     * @brief Copies the off-screen Pixmap to the visible Window via XCopyArea.
     */
    void present();

private:
    void recreateBackBuffer(int width, int height);
    unsigned long resolveColor(geometry::Color color);
    void configureLineAttributes(int lineWidth);
    void renderFrame(const EventCallbacks& callbacks);

    Display* display_ = nullptr;
    int screen_ = 0;
    Window window_ = 0;
    GC gc_ = nullptr;
    Pixmap backBuffer_ = 0;
    Atom wmDeleteMessage_ = 0;

    int width_ = 0;
    int height_ = 0;
    bool running_ = false;
    bool needsRedraw_ = true;

    std::unordered_map<std::uint32_t, unsigned long> colorCache_;
};

/**
 * @brief Parses optional `--smoke-test-ms <ms>` command-line flag for automated verification.
 */
int parseSmokeTestMs(int argc, char* argv[]);

} // namespace ui
