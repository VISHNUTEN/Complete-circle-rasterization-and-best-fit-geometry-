# C++ Circle Rasterization and Best-Fit Geometry

A modern C++17 implementation of the Software Engineer C++ Assignment featuring native X11 double-buffered GUIs, original geometric algorithms, a custom linear algebra solver, and an automated unit-test suite.

---

## Project Overview

The workspace builds two standalone native Linux X11 applications backed by a shared, window-system-independent C++17 geometry library (`geometry_core`):

1. **Problem 1 (`circle_rasterizer`) — Circle Rasterization**
   - Displays a 20×20 grid of gray points with strict separation between canvas pixel coordinates and continuous logical grid coordinates (`[0, 19] × [0, 19]`).
   - Left-clicking and dragging defines an **un-snapped** circle center and live radius preview.
   - Releasing the left mouse button highlights the nearest grid points in blue using **exact Voronoi-cell intersection**, draws the user-defined circle in thick blue, and draws thin red inner and outer boundary circles passing through the closest and farthest selected grid points relative to the original center.
   - Starting a new drag automatically resets the grid and clears previous circles.

2. **Problem 2 (`best_fit_geometry`) — Best-Fit Circle**
   - Displays a 20×20 grid of gray points.
   - Clicking any grid point toggles it between gray (unselected) and blue (selected).
   - Pressing **`G`** computes and draws the least-squares best-fit circle (`x² + y² + Ax + By + C = 0`) using centroid-shifted normal equations solved via custom Gaussian elimination with scaled partial pivoting.
   - Pressing **`C`** clears the grid back to all gray and removes any rendered curve.
   - Handles insufficient (`< 3`), coincident, and collinear points gracefully with an on-screen error message.

3. **Extra Credit (`best_fit_geometry`) — Best-Fit Ellipse**
   - Extends Problem 2 on the same interactive 20×20 grid.
   - Pressing **`E`** computes and renders the best-fit rotated ellipse (`Ax² + Bxy + Cy² + Dx + Ey + F = 0` subject to `4AC - B² = 1`) using PCA-whitened Halír–Flusser direct least squares and a custom cyclic Jacobi symmetric eigensolver.
   - Displays center, semi-major axis `a`, semi-minor axis `b`, orientation angle (degrees), and RMS first-order geometric (Sampson) error, while rejecting `< 5` distinct points, collinear/nearly-collinear sets, degenerate line pairs, and hyperbolic point configurations.

---

## Technologies & Dependencies

- **Language**: C++17 (`-Wall -Wextra -Wpedantic`)
- **Build System**: CMake (≥ 3.16) + CTest
- **Graphics**: Native X11 (`Xlib` + core `Pixmap` double buffering via `XCreatePixmap` / `XCopyArea` — zero third-party GUI or math libraries)
- **OS**: Ubuntu Linux (X11 or Wayland with XWayland)

### Required Ubuntu Packages

Verify or install the required toolchain and X11 development headers:

```bash
sudo apt update
sudo apt install -y g++ cmake make libx11-dev
```

---

## Project Structure

```text
.
├── Assignment.docx                 # Original assignment specification
├── CMakeLists.txt                  # CMake configuration (C++17, CTest)
├── README.md                       # Project documentation
├── .gitignore
├── docs/
│   └── ALGORITHMS.md               # Mathematical derivations, constraints, and complexity
├── src/
│   ├── geometry/                   # Window-independent math and state modules
│   │   ├── GeometryTypes.h         # Point2D, GridIndex, Circle, Ellipse, FitStatus, Color
│   │   ├── Grid.h / Grid.cpp       # 20x20 grid state, hit-testing, canvas<->logical transforms
│   │   ├── CircleRasterizer.h/.cpp # Voronoi-cell circle rasterization & drag session state
│   │   ├── LinearAlgebra.h/.cpp    # Gaussian elimination (partial pivoting) & Jacobi eigensolver
│   │   ├── CircleFitter.h/.cpp     # Algebraic least-squares circle fitter & session state
│   │   └── EllipseFitter.h/.cpp    # PCA-whitened Halír-Flusser direct ellipse fitter
│   └── ui/                         # Native X11 rendering and application entrypoints
│       ├── X11Canvas.h / .cpp      # RAII X11 window, Pixmap double buffer, event loop
│       ├── rasterizer_main.cpp     # Problem 1 executable (circle_rasterizer)
│       └── fitter_main.cpp         # Problem 2 + Extra Credit executable (best_fit_geometry)
└── tests/
    ├── TestHarness.h               # Lightweight C++17 unit-test framework
    ├── test_grid.cpp               # Grid & coordinate-transform tests (5 tests)
    ├── test_circle_rasterizer.cpp  # Voronoi rasterization & drag-session tests (7 tests)
    ├── test_circle_fitter.cpp      # Linear solver, circle fit & session tests (5 tests)
    └── test_ellipse_fitter.cpp     # Jacobi solver, rotated/noisy/degenerate ellipse tests (6 tests)
```

---

## Build Instructions

From the project root directory:

```bash
cmake -S . -B build
cmake --build build -j4
```

This compiles:
- Static libraries: `libgeometry_core.a`, `libui_common.a`
- GUI executables: `build/circle_rasterizer`, `build/best_fit_geometry`
- Unit test executables: `build/test_grid`, `build/test_circle_rasterizer`, `build/test_circle_fitter`, `build/test_ellipse_fitter`

---

## Execution Instructions

### Problem 1: Circle Rasterization
```bash
./build/circle_rasterizer
```

### Problem 2 (+ Extra Credit): Best-Fit Circle & Best-Fit Ellipse
```bash
./build/best_fit_geometry
```

---

## Keyboard & Mouse Controls

### `circle_rasterizer` (Problem 1)
| Input | Action |
|---|---|
| **Left Mouse Down** | Resets previous selection/circles and sets exact un-snapped circle center |
| **Left Mouse Drag** | Continuously updates radius and draws thick blue live preview circle |
| **Left Mouse Release** | Removes preview, highlights nearest grid points in blue, draws thick blue original circle and thin red inner/outer boundary circles |
| **`Esc`** or Window Close | Exits the application |

### `best_fit_geometry` (Problem 2 & Extra Credit)
| Input | Action |
|---|---|
| **Left Mouse Click** | Toggles clicked grid point between gray (unselected) and blue (selected) |
| **`G`** | Fits and displays the least-squares **best-fit circle** in blue (requires ≥ 3 non-collinear points) |
| **`E`** | Fits and displays the **best-fit ellipse** in green (Extra Credit; requires ≥ 5 distinct non-degenerate points) |
| **`C`** | Resets the 20×20 grid to all gray and removes any displayed circle/ellipse |
| **`Esc`** or Window Close | Exits the application |

---

## Automated Testing

Run the full CTest suite from the project root:

```bash
ctest --test-dir build --output-on-failure
```

To inspect individual test cases in detail, run each test binary directly:

```bash
./build/test_grid
./build/test_circle_rasterizer
./build/test_circle_fitter
./build/test_ellipse_fitter
```

Current test coverage includes **4 CTest suites (23 individual unit tests)** verifying:
- 20×20 grid initialization, selection toggling, reset, and hit-testing
- Aspect-ratio-preserving canvas↔logical coordinate transforms without snapping
- Voronoi-cell min/max distances, 8-fold symmetry, non-grid fractional centers, small/zero/large/outside circles, and drag-session lifecycle
- Custom Gaussian elimination with scaled partial pivoting and cyclic Jacobi symmetric eigensolver
- Analytical circle/ellipse recovery, noisy least-squares fits, arbitrary ellipse rotations, extreme scales/eccentricity, and rejection of insufficient, duplicate, collinear, hyperbolic, and non-finite inputs

---

## Mathematical Algorithms & Design Decisions

See [docs/ALGORITHMS.md](file:///home/vishnu-prakash-p-k/Downloads/C++%20Circle%20Rasterization%20and%20Best-Fit%20Geometry/docs/ALGORITHMS.md) for complete mathematical derivations, constraints, tolerances, and complexity analysis.

Key architectural decisions:
- **Separation of Geometry & UI**: All rasterization, linear algebra, and fitting logic resides in `src/geometry/` with zero X11 dependencies, enabling fast deterministic unit testing.
- **Aspect-Ratio-Locked Square Grid**: `Grid` computes a uniform pixel step from `min(availWidth, availHeight)` so circles and ellipses never stretch when the window is resized into non-square dimensions.
- **Core X11 Double Buffering**: `X11Canvas` renders into an off-screen `Pixmap` and blits atomically via `XCopyArea`, eliminating flicker without requiring `libXext` or external toolkits.

---

## Known Limitations

- **Algebraic vs. Geometric Least Squares**: Both `CircleFitter` and `EllipseFitter` solve closed-form algebraic least-squares objectives (Sampson error is reported for diagnostics) rather than iterative non-linear Gauss–Newton/Levenberg–Marquardt orthogonal distance minimization. For partial noisy arcs with high curvature mismatch, algebraic fits can exhibit slight curvature bias.
- **Discrete Integer Grid Sampling**: Selecting points on a 20×20 integer lattice limits point precision to integer coordinates; small arcs whose curvature approximates a line or hyperbola may not admit a valid fitted ellipse and will intentionally report a degeneracy message.
- **X11 Environment Requirement**: Launching the GUI executables requires an active X11 display (`DISPLAY` set, e.g., native Xorg or XWayland).
