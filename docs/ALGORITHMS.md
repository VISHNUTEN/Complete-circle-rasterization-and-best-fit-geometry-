# Mathematical Algorithms and Numerical Design

This document details the geometric representations, equations, constraints, tolerances, degeneracy handling, and computational complexity of all algorithms implemented in `src/geometry/`.

---

## 1. Coordinate System Separation (`Grid`)

The 20×20 grid lives in continuous **logical grid space** where discrete point $(i, j)$ ($i, j \in \{0, 1, \dots, 19\}$) is located at $(x, y) = (i, j)$ with unit lattice spacing $1.0$.

Given a canvas of pixel dimensions $(W, H)$ with fixed margins (`kSideMarginPixels = 48`, `kTopMarginPixels = 48`, `kBottomMarginPixels = 52`):

$$\Delta = \frac{\min(W - 2 m_{\text{side}},\; H - m_{\text{top}} - m_{\text{bottom}})}{N - 1}, \qquad N = 20$$

$$\text{origin}_x = \frac{W - (N - 1)\Delta}{2}, \qquad \text{origin}_y = m_{\text{top}} + \frac{(H - m_{\text{top}} - m_{\text{bottom}}) - (N - 1)\Delta}{2}$$

Bidirectional transforms preserve a strict 1:1 aspect ratio so circles and ellipses remain geometrically undistorted on any non-square window resize:

$$\text{logicalToCanvas}(x, y) = (\text{origin}_x + x\Delta,\; \text{origin}_y + y\Delta)$$

$$\text{canvasToLogical}(p_x, p_y) = \left(\frac{p_x - \text{origin}_x}{\Delta},\; \frac{p_y - \text{origin}_y}{\Delta}\right)$$

`canvasToLogical` returns continuous floating-point coordinates without integer rounding so circle centers in Problem 1 are never snapped to grid points.

---

## 2. Problem 1: Circle Rasterization (`CircleRasterizer`)

### 2.1 Voronoi-Cell Intersection Criterion

Each grid point $P_{i,j} = (i, j)$ on the unit lattice owns a closed square Voronoi cell extending half a grid spacing in each coordinate direction:

$$V_{i,j} = [i - 0.5,\; i + 0.5] \times [j - 0.5,\; j + 0.5]$$

Given a continuous user-defined circle with center $C = (c_x, c_y)$ and radius $R \ge 0$, consider the continuous Euclidean distance function $f(X) = \|X - C\|_2$ on $V_{i,j}$:

1. **Minimum distance** $d_{\min}(C, V_{i,j})$ is attained at the closest point inside the square:
   $$x^* = \operatorname{clamp}(c_x,\; i - 0.5,\; i + 0.5), \qquad y^* = \operatorname{clamp}(c_y,\; j - 0.5,\; j + 0.5)$$
   $$d_{\min} = \sqrt{(c_x - x^*)^2 + (c_y - y^*)^2}$$
   If $C \in V_{i,j}$, then $d_{\min} = 0$.

2. **Maximum distance** $d_{\max}(C, V_{i,j})$ is attained at the farthest corner of $V_{i,j}$:
   $$\Delta x_{\max} = \max(|c_x - (i - 0.5)|,\; |c_x - (i + 0.5)|)$$
   $$\Delta y_{\max} = \max(|c_y - (j - 0.5)|,\; |c_y - (j + 0.5)|)$$
   $$d_{\max} = \sqrt{\Delta x_{\max}^2 + \Delta y_{\max}^2}$$

Because $V_{i,j}$ is compact and connected, by the Intermediate Value Theorem $f(V_{i,j}) = [d_{\min}, d_{\max}]$. Therefore, the circle circumference intersects $V_{i,j}$ if and only if:

$$d_{\min} - \epsilon \le R \le d_{\max} + \epsilon, \qquad \epsilon = 10^{-9}$$

### 2.2 Justification vs. Fixed Radial Tolerance

A naive fixed radial band $| \|P_{i,j} - C\|_2 - R | \le 0.5$ can produce **diagonal gaps**: the distance from a cell corner $(i + 0.5, j + 0.5)$ to each of its four adjacent grid centers is $\sqrt{0.5^2 + 0.5^2} = \sqrt{2}/2 \approx 0.7071 > 0.5$. A circle passing near a diagonal cell corner can miss all four surrounding points under a `0.5` radial band.

Because the Voronoi cells $\{V_{i,j}\}$ tile $\mathbb{R}^2$ without gaps, testing exact Voronoi intersection $d_{\min} \le R \le d_{\max}$ guarantees:
- **Zero gaps** (every point on the circle inside the grid lies in at least one selected Voronoi cell).
- **8-connected rasterization** along arbitrary angles, collapsing to radial half-width `0.5` along cardinal axes ($\theta = 0^\circ, 90^\circ$) and $\sqrt{2}/2$ along $45^\circ$ diagonals.

### 2.3 Inner and Outer Boundary Circles

Let $S = \{P_{i,j} : d_{\min} - \epsilon \le R \le d_{\max} + \epsilon\}$ be the set of selected grid points. When $S \ne \emptyset$:

$$R_{\text{inner}} = \min_{P \in S} \|P - C\|_2, \qquad R_{\text{outer}} = \max_{P \in S} \|P - C\|_2$$

Both boundary circles share the original un-snapped user center $C$.

### 2.4 Edge Cases & Complexity

- **Zero radius ($R = 0$)**: Selects the grid point(s) whose Voronoi cell contains $C$ (if $C$ lies within $[-0.5, 19.5]^2$); returns empty selection if $C$ is outside.
- **Outside/negative/non-finite inputs**:Bounding-box pruning restricts scanning to `[floor(cx - R - sqrt(2)/2), ceil(cx + R + sqrt(2)/2)]` clamped to $[0, 19]$. Circles completely outside the grid or with $R < 0$ / non-finite values safely return `hasSelectedPoints = false`.
- **Complexity**: $O(k)$ where $k \le N^2$ is the number of grid cells intersecting the bounding box (at most $400$ for a 20×20 grid); $O(|S|)$ memory.

---

## 3. Problem 2: Least-Squares Circle Fitting (`CircleFitter`)

### 3.1 Algebraic Model & Centroid Shifting

A circle with center $(c_x, c_y)$ and radius $R$ satisfies:

$$x^2 + y^2 + A x + B y + C = 0, \qquad A = -2 c_x,\quad B = -2 c_y,\quad C = c_x^2 + c_y^2 - R^2$$

To avoid ill-conditioning when points lie far from the origin (e.g., clustered near $(18, 18)$), coordinates are first shifted to the centroid $(\bar{x}, \bar{y})$:

$$u_i = x_i - \bar{x}, \qquad v_i = y_i - \bar{y}$$

Minimizing the algebraic residual $\sum_{i=1}^{m} \big(u_i^2 + v_i^2 + A' u_i + B' v_i + C'\big)^2$ yields the $3 \times 3$ normal equations:

$$\begin{bmatrix} \sum u_i^2 & \sum u_i v_i & \sum u_i \\ \sum u_i v_i & \sum v_i^2 & \sum v_i \\ \sum u_i & \sum v_i & m \end{bmatrix} \begin{bmatrix} A' \\ B' \\ C' \end{bmatrix} = -\begin{bmatrix} \sum u_i(u_i^2 + v_i^2) \\ \sum v_i(u_i^2 + v_i^2) \\ \sum (u_i^2 + v_i^2) \end{bmatrix}$$

This $3 \times 3$ system is solved using our custom **Gaussian elimination with scaled partial pivoting** (`linalg::solveLinearSystem`), which checks pivot-to-row-norm ratios against `singularTol = 1e-12`.

### 3.2 Parameter Recovery

From $(A', B', C')$:

$$u_c = -\frac{A'}{2}, \qquad v_c = -\frac{B'}{2}, \qquad R^2 = u_c^2 + v_c^2 - C'$$

$$c_x = \bar{x} + u_c, \qquad c_y = \bar{y} + v_c, \qquad R = \sqrt{R^2}$$

The reported diagnostic error is the root-mean-square radial error:

$$\text{RMS}_{\text{circle}} = \sqrt{\frac{1}{m} \sum_{i=1}^{m} \left(\|(x_i, y_i) - (c_x, c_y)\|_2 - R\right)^2}$$

### 3.3 Degeneracy & Limitations

- **Insufficient / non-finite**: Rejects $m < 3$ (`InsufficientPoints`) and any NaN/Inf coordinate (`InvalidInput`).
- **Coincident & collinear points**: Checks the $2 \times 2$ scatter matrix $S = \begin{bmatrix} S_{uu} & S_{uv} \\ S_{uv} & S_{vv} \end{bmatrix}$. If $\operatorname{tr}(S) \le 10^{-9}$ (coincident points) or $\det(S) \le 10^{-10} (\operatorname{tr}(S)/2)^2$ (collinear or $< 3$ distinct non-collinear points), returns `CollinearOrDegenerate`.
- **Non-positive radius**: Rejects $R^2 \le 10^{-12}$ or non-finite values.
- **Complexity**: $O(m)$ accumulation + $O(1)$ ($3 \times 3$) Gaussian elimination; $O(1)$ extra memory.
- **Known limitation**: Algebraic fitting minimizes squared differences of $x^2 + y^2 + Ax + By + C$ (weighted roughly by $2R$ times geometric radial error), which differs slightly from non-linear geometric least squares on noisy partial arcs.

---

## 4. Extra Credit: Direct Best-Fit Ellipse (`EllipseFitter`)

### 4.1 Conic Model & Ellipse Constraint

A general 2D conic is defined by:

$$F(x, y) = A x^2 + B x y + C y^2 + D x + E y + F_0 = 0$$

It represents an ellipse if and only if the discriminant satisfies $B^2 - 4AC < 0$ (equivalently $4AC - B^2 > 0$). Because the equation is homogeneous up to a nonzero scalar, **Halír–Flusser direct least-squares fitting** enforces the quadratic normalization constraint:

$$4 A C - B^2 = 1 \iff \mathbf{a}_1^T C_1 \mathbf{a}_1 = 1, \qquad \mathbf{a}_1 = \begin{bmatrix} A \\ B \\ C \end{bmatrix}, \quad C_1 = \begin{bmatrix} 0 & 0 & 2 \\ 0 & -1 & 0 \\ 2 & 0 & 0 \end{bmatrix}$$

Unlike unconstrained conic fitting (which can return hyperbolas or parabolas on noisy or arc-sampled points), this constraint guarantees a valid elliptic conic.

### 4.2 PCA Whitening for Numerical Stability

Before constructing the conic scatter matrices, points are centered at $(\bar{x}, \bar{y})$ and whitened along the principal axes of the $2 \times 2$ covariance matrix (diagonalized via `linalg::jacobiEigenSymmetric`):

1. If $\lambda_{\min} \le 10^{-11} \lambda_{\max}$, points are collinear or nearly collinear $\implies$ `CollinearOrDegenerate`.
2. Projecting onto the principal eigenvectors $\mathbf{e}_{\text{major}}, \mathbf{e}_{\text{minor}}$ and scaling by $\sigma_{\text{major}} = \sqrt{\lambda_{\max}/m}$ and $\sigma_{\text{minor}} = \sqrt{\lambda_{\min}/m}$ transforms any valid ellipse—even at $10^6$ offsets, $10^{-6}$ scales, or $100:1$ aspect ratios—into $O(1)$ well-conditioned coordinates $(u_i, v_i)$ where $D_2^T D_2 = m I_3$.

### 4.3 Reduced Symmetric Eigenproblem

Splitting the design matrix into quadratic $D_1 = [u_i^2,\; u_i v_i,\; v_i^2]$ and linear $D_2 = [u_i,\; v_i,\; 1]$ blocks gives $S_1 = D_1^T D_1$, $S_2 = D_1^T D_2$, $S_3 = D_2^T D_2$.

Eliminating the unconstrained linear coefficients $\mathbf{a}_2 = [D, E, F_0]^T$ via $S_3 \mathbf{a}_2 = -S_2^T \mathbf{a}_1$ (solved column-by-column using `linalg::solveLinearSystem` to form $T = -S_3^{-1} S_2^T$) yields the $3 \times 3$ symmetric reduced scatter matrix:

$$M_0 = S_1 + S_2 T$$

We eigendecompose $M_0 = Q \Sigma Q^T$ ($\sigma_0 \le \sigma_1 \le \sigma_2$) using `linalg::jacobiEigenSymmetric`:
- If $\sigma_1 \le 10^{-10} \sigma_2$, the quadratic nullspace has dimension $\ge 2$ (e.g., 4 collinear points + 1 off-line point forming a degenerate line pair) $\implies$ `CollinearOrDegenerate`.
- **Exact / Zero-Noise Branch** ($\sigma_0 \le 10^{-11} \sigma_2$): The unique null vector $\mathbf{q}_0$ is tested for $4 a c - b^2 > 10^{-10} \|\mathbf{q}_0\|^2$; if $\le 0$, the exact conic is a hyperbola/parabola and is rejected as `CollinearOrDegenerate`.
- **Noisy Positive-Definite Branch** ($\sigma_0 > 10^{-11} \sigma_2$): Substituting $\mathbf{a}_1 = W \mathbf{y}$ with $W = Q \Sigma^{-1/2}$ transforms the generalized eigenproblem $M_0 \mathbf{a}_1 = \lambda C_1 \mathbf{a}_1$ into the real symmetric $3 \times 3$ eigenproblem:
  $$K \mathbf{y} = \mu \mathbf{y}, \qquad K = W^T C_1 W, \quad \mu = \frac{1}{\lambda}$$
  The eigenvector $\mathbf{y}_{\max}$ for the largest positive eigenvalue $\mu_{\max} > 0$ yields $\mathbf{a}_1 = W \mathbf{y}_{\max}$, strictly satisfying $4ac - b^2 > 0$.

### 4.4 Parameter Extraction, Real-Ellipse Validation & Sampson Error

Transforming $Q_w$ back to centroid-shifted coordinates via $Q_c = P^T Q_w P$ produces $(a, b, c, d, e, f)$ with $a > 0$ and $\Delta = 4ac - b^2 > 0$:

- **Center offset**:
  $$u_c = \frac{be - 2cd}{\Delta}, \qquad v_c = \frac{bd - 2ae}{\Delta}$$
- **Real-ellipse check**: Constant evaluated at center is $f_c = a u_c^2 + b u_c v_c + c v_c^2 + d u_c + e v_c + f$. A real non-degenerate ellipse requires $-f_c > 0$ (rejecting imaginary conics like $x^2 + y^2 + 1 = 0$ or point conics $f_c = 0$).
- **Semi-axes**: From eigenvalues of $\begin{bmatrix} a & b/2 \\ b/2 & c \end{bmatrix}$,
  $$\lambda_{\max} = \frac{a + c + \sqrt{(a - c)^2 + b^2}}{2}, \qquad \lambda_{\min} = \min\!\left(\lambda_{\max},\; \frac{\Delta}{4 \lambda_{\max}}\right)$$
  $$r_{\text{major}} = \sqrt{\frac{-f_c}{\lambda_{\min}}} \ge r_{\text{minor}} = \sqrt{\frac{-f_c}{\lambda_{\max}}} > 0$$
- **Orientation** $\theta \in (-\pi/2, \pi/2]$: Direction of the eigenvector corresponding to $\lambda_{\min}$ (choosing $(c - \lambda_{\min}, -b/2)$ when $a \le c$ and $(-b/2, a - \lambda_{\min})$ when $a > c$), or $0$ when circular ($\sqrt{(a-c)^2 + b^2} \le 10^{-13}(a + c)$).
- **Sampson RMS geometric error**:
  $$\text{RMS}_{\text{ellipse}} = \sqrt{\frac{1}{m} \sum_{i=1}^{m} \left(\frac{F_c(dx_i, dy_i)}{\|\nabla F_c(dx_i, dy_i)\|_2}\right)^2}$$

### 4.5 Degeneracy Guards & Complexity

- Rejects `< 5` total points, `< 5` geometrically distinct points (within relative tolerance `1e-11 * diagSpan`), NaN/Inf inputs, coincident/collinear/nearly-collinear sets, 4-collinear + 1 off-line line pairs, exact hyperbolic/parabolic 5-point sets, imaginary conics ($f_c \ge 0$), and exploded semi-axes (`semiMajor > 1e4 * diagSpan` or `semiMinor < 1e-8 * diagSpan`).
- **Complexity**: $O(m \cdot k)$ distinctness check (where $k \le m$) + $O(m)$ scatter accumulation + $O(1)$ ($2 \times 2$ and $3 \times 3$) Jacobi eigensolves and $3 \times 3$ Gaussian elimination.
