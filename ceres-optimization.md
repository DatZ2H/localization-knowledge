# Ceres Optimization: Scan Matching & Pose Graph Deep-Dive

> **Đối tượng:** Team Software — đặc biệt kỹ sư maintain/port C# Cartographer.
> **Mục tiêu:** Hiểu đủ sâu toán học và implementation của Ceres trong Cartographer để: (1) debug scan matching issues, (2) đánh giá trade-offs khi port sang C#, (3) tune weights có cơ sở.
> **Prerequisite:** Đã đọc [Layer 2 — SLAM Building Blocks](slam-building-blocks.md) (§Scan Matching, §Pose Graph).
> **Đọc trong:** 30-40 phút.
> **Phiên bản:** 2026-03-17 | **Phenikaa-X context:** Cartographer C#/.NET, differential drive, 2D LiDAR + IMU + Encoders, sàn epoxy.

---

## Table of Contents

1. [Scan Matching Cost Function](#1-scan-matching-cost-function)
2. [Bicubic Interpolation — Tại Sao Grid Cần Continuous Function](#2-bicubic-interpolation--tại-sao-grid-cần-continuous-function)
3. [Automatic Differentiation & Jet Type](#3-automatic-differentiation--jet-type)
4. [Levenberg-Marquardt — Convergence Strategy](#4-levenberg-marquardt--convergence-strategy)
5. [FastCorrelativeScanMatcher — Branch and Bound](#5-fastcorrelativescanmatcher--branch-and-bound)
6. [Ceres vs g2o Benchmark](#6-ceres-vs-g2o-benchmark)
7. [C# Port — Auto-Differentiation Strategy](#7-c-port--auto-differentiation-strategy)

---

## 1. Scan Matching Cost Function

CeresScanMatcher2D là "trái tim" của Local SLAM — chạy mỗi LiDAR scan (~10 lần/giây). Nó tối ưu 3 biến: **Δx, Δy, Δθ** (pose correction từ initial guess).

### 1.1 Ba Thành Phần Cost

```
Total Cost = C_occupied + C_translation + C_rotation

C_occupied    = w_occ × Σᵢ (1 - M_smooth(T(ξ) × hᵢ))²
C_translation = w_trans × ‖t(ξ) - t_prior‖²
C_rotation    = w_rot × (θ(ξ) - θ_prior)²
```

| Thành phần | Ý nghĩa | "Kéo" pose về đâu |
|------------|---------|-------------------|
| **C_occupied** | Scan khớp map tốt đến đâu | Vị trí mà scan points nằm trên cells có probability cao |
| **C_translation** | Pose mới xa initial guess bao nhiêu | Initial guess (từ Pose Extrapolator) |
| **C_rotation** | Góc xoay xa initial guess bao nhiêu | Initial guess rotation |

### 1.2 Ký Hiệu Chi Tiết

```
ξ = (Δx, Δy, Δθ)     Pose correction — 3 biến cần tìm
hᵢ                     Scan point thứ i (tọa độ trong robot frame)
T(ξ)                   Transform matrix từ ξ:
                        ┌ cos(Δθ)  -sin(Δθ)  Δx ┐
                        │ sin(Δθ)   cos(Δθ)  Δy │
                        └    0         0      1  ┘

M_smooth(x, y)          Probability grid với bicubic interpolation
                        → giá trị liên tục trong [0, 1]
                        → 1 = chắc chắn occupied, 0 = chắc chắn free

t_prior, θ_prior        Initial guess từ Pose Extrapolator
w_occ, w_trans, w_rot   Weights (config parameters)
```

### 1.3 Weights — Chỉ Tỉ Lệ Tương Đối Có Ý Nghĩa

```
Config mặc định:
  occupied_space_weight  = 1.0
  translation_weight     = 10.0
  rotation_weight        = 40.0

Ý nghĩa tỉ lệ:
  rotation (40) >> translation (10) > occupied (1)
  → Ceres rất "miễn cưỡng" xoay khác initial guess
  → Xoay ít hơn dịch chuyển
  → Scan matching tinh chỉnh nhẹ quanh initial guess

Tương đương:
  (1.0, 10.0, 40.0) ≡ (0.1, 1.0, 4.0) ≡ (10, 100, 400)
  → Chỉ tỉ lệ quyết định behavior, không phải giá trị tuyệt đối
```

> [!NOTE]
> **Phenikaa-X tuning**: Trên sàn epoxy, odometry rotation drift nhanh → initial guess θ có thể sai. Nếu `rotation_weight` quá cao → Ceres "tin" initial guess θ (sai) → match sai. **Giảm `rotation_weight`** hoặc bật `use_online_correlative_scan_matching` để có initial guess tốt hơn.

### 1.4 Residual Structure

Ceres minimize tổng bình phương residuals. Mỗi thành phần tạo residuals riêng:

```
Occupied space: N residuals (1 per scan point)
  r_i = w_occ × (1 - M_smooth(T(ξ) × hᵢ))
  → Muốn mỗi scan point nằm ở cell probability cao (occupied)
  → r_i nhỏ = scan point khớp tốt

Translation: 2 residuals
  r_tx = w_trans × (Δx - Δx_prior)
  r_ty = w_trans × (Δy - Δy_prior)

Rotation: 1 residual
  r_θ = w_rot × (Δθ - Δθ_prior)

Total residuals: N + 3
Total cost: Σ r²
```

---

## 2. Bicubic Interpolation — Tại Sao Grid Cần Continuous Function

### 2.1 Vấn Đề

Probability grid M(x, y) chỉ có giá trị tại **tâm mỗi cell** (discrete — 5cm intervals). Nhưng Ceres cần:

1. **Evaluate M tại bất kỳ (x, y)** — scan point sau transform T(ξ) × hᵢ không nhất thiết rơi đúng tâm cell
2. **Gradient ∂M/∂x, ∂M/∂y** — Ceres cần gradient để optimize (biết hướng nào cost giảm)

Nếu dùng **nearest neighbor** (lấy cell gần nhất):
- M không liên tục → gradient = 0 gần như mọi nơi, vô hạn tại ranh giới cell
- Ceres không thể optimize → stuck

Nếu dùng **bilinear interpolation**:
- M liên tục nhưng gradient **không liên tục** (kink tại ranh giới cell)
- Ceres có thể optimize nhưng convergence kém, jittery

### 2.2 Bicubic Interpolation

Cartographer dùng **bicubic interpolation** M_smooth:

```
Bicubic Interpolation:

Cho điểm (x, y) cần evaluate:
1. Tìm 4×4 = 16 cells xung quanh
2. Fit cubic polynomial qua 16 giá trị
3. Evaluate polynomial tại (x, y)

Kết quả:
  ✓ M_smooth liên tục
  ✓ Gradient ∂M_smooth/∂x, ∂M_smooth/∂y liên tục
  ✓ Ceres converge nhanh và mượt

Ảnh hưởng:
  Grid resolution (5cm) + bicubic → effective resolution tốt hơn
  Scan point ở giữa 2 cells vẫn có giá trị meaningful
```

```
Grid (discrete):              M_smooth (continuous):

  ┌───┬───┬───┬───┐           ╭───────────────────╮
  │0.1│0.3│0.8│0.9│           │ ·  ╱ ╲  .   .   . │
  ├───┼───┼───┼───┤    →      │ ╱     ╲ . ▐█████▌│
  │0.2│0.7│0.9│0.8│           │    smooth  ▐█████▌│
  ├───┼───┼───┼───┤           │    surface ▐█████▌│
  │0.1│0.2│0.3│0.4│           │ ·  ·  ╲ ╱  .   . │
  └───┴───┴───┴───┘           ╰───────────────────╯
  Gradient không defined       Gradient defined everywhere
```

### 2.3 Chain Rule — Từ M_smooth đến Jacobian

Ceres cần Jacobian: ∂r_i/∂ξ (derivative của residual theo pose correction).

```
Chain rule:

∂r_i/∂ξ = ∂(1 - M_smooth(T(ξ) × hᵢ))/∂ξ
         = -∂M_smooth/∂p × ∂(T(ξ) × hᵢ)/∂ξ

Trong đó:
  p = T(ξ) × hᵢ = vị trí scan point trên map sau transform
  ∂M_smooth/∂p = gradient spatial của map (từ bicubic interpolation) ← cần continuous!
  ∂(T(ξ) × hᵢ)/∂ξ = Jacobian của transform (analytic — biết chính xác)

Cụ thể cho 2D:
  ∂(T(ξ) × hᵢ)/∂ξ = ┌ 1   0   -sin(Δθ)×hᵢx - cos(Δθ)×hᵢy ┐
                       └ 0   1    cos(Δθ)×hᵢx - sin(Δθ)×hᵢy ┘
```

> [!IMPORTANT]
> **Đây là phần khó nhất khi port C#**: Nếu dùng analytic derivatives (Option A trong Section 7), cần implement chain rule trên chính xác. Bicubic interpolation gradient + transform Jacobian. Sai 1 dấu → scan matching diverge.

---

## 3. Automatic Differentiation & Jet Type

### 3.1 Ba Cách Tính Derivative

| Phương pháp | Cơ chế | Pros | Cons |
|-------------|--------|------|------|
| **Analytic** | Viết tay công thức derivative | Nhanh nhất | Dễ sai, khó maintain |
| **Numerical** | f'(x) ≈ (f(x+h) - f(x-h)) / 2h | Đơn giản | Chậm (nhiều evaluations), không exact |
| **Automatic (AD)** | Dual numbers, operator overloading | Exact, auto, maintainable | ~40% chậm hơn analytic |

Ceres dùng **Automatic Differentiation** — trung gian giữa analytic và numerical.

### 3.2 Dual Numbers — Ý Tưởng Cốt Lõi

Mở rộng số thực bằng thêm thành phần **infinitesimal ε** (với ε² = 0):

```
a + bε    (a = giá trị, b = derivative)

Phép tính:
  (a + bε) + (c + dε) = (a+c) + (b+d)ε
  (a + bε) × (c + dε) = ac + (ad + bc)ε + bdε² = ac + (ad + bc)ε
                                                   ↑vì ε² = 0

Ví dụ: f(x) = x² tại x = 3
  f(3 + 1ε) = (3 + ε)² = 9 + 6ε
              → f(3) = 9 ← giá trị
              → f'(3) = 6 ← derivative!   (đúng: d(x²)/dx = 2x = 6)
```

### 3.3 Jet Type trong Ceres

Ceres extend dual numbers cho N biến: `Jet<T, N>` — mỗi Jet chứa giá trị + N partial derivatives.

```cpp
// Ceres Jet: a + Σᵢ vᵢεᵢ   (N thành phần vi phân)
template <typename T, int N>
struct Jet {
  T a;           // scalar value
  T v[N];        // N infinitesimal components = partial derivatives
};

// Cho scan matching: N = 3 (Δx, Δy, Δθ)
Jet<double, 3> delta_x(Δx, 0);   // v = [1, 0, 0] — derivative theo Δx = 1
Jet<double, 3> delta_y(Δy, 1);   // v = [0, 1, 0]
Jet<double, 3> delta_theta(Δθ, 2); // v = [0, 0, 1]
```

### 3.4 Operator Overloading — Chain Rule Tự Động

Mọi phép toán (+, ×, sin, cos, ...) được overload cho Jet:

```cpp
// Ví dụ: sin cho Jet
Jet<T,N> sin(Jet<T,N> x) {
  return Jet<T,N>(
    sin(x.a),                          // giá trị: sin(a)
    cos(x.a) * x.v                     // derivative: cos(a) × v  (chain rule!)
  );
}

// Khi code cost function:
template <typename T>
bool operator()(const T* pose, T* residual) const {
  T cos_theta = cos(pose[2]);       // Khi T=double: chỉ tính cos
  T sin_theta = sin(pose[2]);       // Khi T=Jet: tính cos + derivative tự động
  // ... transform scan points, evaluate M_smooth ...
}
```

**Cơ chế:** Ceres gọi cost function 2 cách:
1. `T = double` → chỉ tính residual (giá trị)
2. `T = Jet<double, 3>` → tính residual + Jacobian **tự động** qua operator overloading

### 3.5 Performance

```
Automatic Differentiation vs alternatives:

Analytic (viết tay):      1.00× (baseline)
Automatic (Jet):          1.40× (40% chậm hơn)
Numerical (finite diff):  2.5-7× (phụ thuộc N)

Tại sao Ceres chọn AD:
  - 40% chậm hơn analytic nhưng KHÔNG BAO GIỜ sai derivative
  - Analytic: sai 1 dấu → scan matching diverge, debug rất khó
  - Numerical: xấp xỉ → inaccurate gradient → convergence kém
  - AD: code cost function 1 lần, derivative tự động + exact
```

---

## 4. Levenberg-Marquardt — Convergence Strategy

### 4.1 Ý Tưởng

Levenberg-Marquardt (LM) kết hợp 2 thuật toán:

```
Gauss-Newton: nhanh khi gần minimum, NHƯNG diverge nếu xa
Gradient Descent: chậm nhưng luôn đi đúng hướng

LM = adaptive blend:
  λ nhỏ → thiên Gauss-Newton (nhanh, khi gần minimum)
  λ lớn → thiên Gradient Descent (safe, khi xa minimum)

Mỗi iteration:
  1. Thử step bằng current λ
  2. Nếu cost giảm → chấp nhận, giảm λ (aggressive hơn)
  3. Nếu cost tăng → reject, tăng λ (safe hơn)
```

### 4.2 Convergence Criteria

Ceres dừng khi **bất kỳ điều kiện nào** thỏa mãn:

| Criterion | Mô tả | Default (scan matching) |
|-----------|--------|------------------------|
| `max_num_iterations` | Số iteration tối đa | 20 |
| Gradient norm | ‖∇Cost‖ < tolerance → đã ở minimum | 1e-10 |
| Step size | ‖Δξ‖ < tolerance → không thay đổi nữa | 1e-10 |
| Cost change | ΔCost/Cost < tolerance → cost không giảm nữa | 1e-10 |
| **Function tolerance** | Relative decrease in cost | 1e-6 |

**Thực tế scan matching**: Thường converge trong **3-10 iterations** (tổng ~5-15ms). Max 20 iterations hiếm khi cần — nếu cần hết 20 → initial guess quá xa, xem lại Pose Extrapolator hoặc bật correlative scan matcher.

### 4.3 Khi Không Converge

```
Scenario: initial guess sai nhiều → Ceres không tìm được minimum tốt

Ceres behavior:
  - Chạy hết max_num_iterations
  - Return best result so far (KHÔNG crash)
  - summary.termination_type != CONVERGENCE

Hệ quả:
  - Pose output có thể SAI
  - Cost cao → signal cho application layer (xem Layer 4b)
  - Scan tiếp theo dùng pose sai làm base → drift nhanh

Mitigation:
  1. Bật RealTimeCorrelativeScanMatcher → initial guess tốt hơn
  2. Monitor Ceres iterations count → spike = warning
  3. Nếu iterations = max liên tục → transition DEGRADED
```

### 4.4 Hessian và Covariance

Tại điểm hội tụ, Ceres có thể cung cấp **Hessian matrix** (≈ nghịch đảo covariance):

```
Hessian H ≈ JᵀJ     (J = Jacobian tại solution)
Covariance ≈ H⁻¹    (nghịch đảo Hessian)

Ý nghĩa:
  Covariance nhỏ → minimum "sắc" → pose chính xác, confident
  Covariance lớn → minimum "phẳng" → pose uncertain

Ứng dụng:
  Dùng covariance làm confidence proxy (xem Layer 4b §2.4)
  Extract từ: ceres::Covariance::Compute()
```

> [!NOTE]
> **Phenikaa-X**: Extract covariance từ Ceres summary → dùng làm confidence signal cho state machine. Effort trung bình (cần thêm code vào scan matching pipeline) nhưng cho signal chất lượng cao hơn chỉ dùng cost value.

---

## 5. FastCorrelativeScanMatcher — Branch and Bound

FastCorrelativeScanMatcher dùng trong **Global SLAM** (constraint search, loop closure) — khác CeresScanMatcher (Local SLAM, real-time).

### 5.1 Tại Sao Cần

```
Bối cảnh: Global SLAM cần kiểm tra
  "Live scan này có khớp với frozen submap ở xa không?"

CeresScanMatcher: KHÔNG DÙNG ĐƯỢC — local optimizer, cần initial guess gần
FastCorrelative:  TÌM GLOBAL — search toàn bộ window, tìm best match
```

### 5.2 Precomputed Grid Stack

Branch and bound cần **upper bound** nhanh. Cartographer precompute multi-resolution grid:

```
Resolution Stack (branch_and_bound_depth = 7):

Level 0: grid gốc (5cm resolution)        ← exact score
Level 1: 2× coarser (10cm)                ← max value trong 2×2 block
Level 2: 4× coarser (20cm)                ← max value trong 4×4 block
Level 3: 8× coarser (40cm)
Level 4: 16× coarser (80cm)
Level 5: 32× coarser (1.6m)
Level 6: 64× coarser (3.2m)               ← coarsest

Property: score ở level cao ≥ score ở level thấp (upper bound)
→ Nếu upper bound < best_score → prune cả nhánh (không cần check chi tiết)
```

```
Ví dụ grid stack:

Level 6 (3.2m cells):     Level 0 (5cm cells):
┌─────────────────┐       ┌─┬─┬─┬─┬─┬─┬─┬─┐
│                 │       │ │ │█│█│ │ │ │ │
│    max = 0.9    │  →    ├─┼─┼─┼─┼─┼─┼─┼─┤
│                 │       │ │█│█│ │ │ │ │ │
│                 │       ├─┼─┼─┼─┼─┼─┼─┼─┤
└─────────────────┘       │ │ │ │ │█│█│ │ │
1 cell = 64×64 original   └─┴─┴─┴─┴─┴─┴─┴─┘
                           detail visible only at fine level
```

### 5.3 Branch and Bound Algorithm

```
Search Window: (x_min, x_max) × (y_min, y_max) × (θ_min, θ_max)

Algorithm:
1. Enumerate tất cả candidate poses trong search window ở coarsest level
2. Với mỗi candidate:
   a. Evaluate score ở current level (dùng precomputed grid)
   b. Nếu score < best_score → PRUNE (bỏ cả nhánh)
   c. Nếu score ≥ best_score:
      - Nếu ở level 0 → exact score → cập nhật best_score nếu cao hơn
      - Nếu chưa ở level 0 → BRANCH xuống level thấp hơn (4 children)
3. Return best pose nếu best_score > min_score

Hiệu quả pruning:
  Brute-force: hàng triệu candidates
  Branch & bound: vài nghìn evaluations (prune 99%+)
```

### 5.4 min_score Threshold

```
min_score (default 0.55):
  → Score tối thiểu để chấp nhận match là valid constraint

Quá thấp (0.3):
  ✅ Tìm được nhiều constraint hơn
  ❌ False positive loop closure → pose graph sai
  ❌ Huber loss trong optimization phải filter outlier

Quá cao (0.8):
  ✅ Chỉ accept match rất tốt → ít false positive
  ❌ Miss valid constraint → ít loop closure → drift tích lũy
  ❌ Recovery chậm (cần score rất cao mới establish constraint)
```

**Score = trung bình probability** tại vị trí scan points trên grid:
- Score 1.0 → mọi scan point nằm trên cell occupied (match hoàn hảo)
- Score 0.5 → trung bình 50% probability → match nghi ngờ
- Score 0.0 → mọi scan point nằm ở free space (hoàn toàn sai)

### 5.5 Performance Characteristics

```
Factors ảnh hưởng speed:

Search window size:    lớn → chậm (nhiều candidates)
Grid resolution:       cao (nhỏ) → chậm (nhiều cells)
branch_and_bound_depth: sâu → chậm nhưng prune hiệu quả hơn
Number of scan points: nhiều → chậm (evaluate score per point)
Map complexity:        complex → ít prune (nhiều vùng score cao)

Thực tế: 10-200ms per search (tùy map size và search window)
→ Chạy background thread, KHÔNG ảnh hưởng real-time Local SLAM
```

---

## 6. Ceres vs g2o Benchmark

### 6.1 Kết Quả Từ Qiu et al. (2025)

Paper mới nhất so sánh trực tiếp Ceres vs g2o trong Cartographer scan matching:

| Metric | Ceres | g2o | Chênh lệch |
|--------|-------|-----|------------|
| **RMSE** (Root Mean Square Error) | 0.496 | 0.516 | Ceres tốt hơn 3.9% |
| **Latency** (per scan match) | 1.14 ms | 1.59 ms | Ceres nhanh hơn 28% |
| **Iterations** (trung bình) | 13 | 23 | Ceres ít iteration hơn 43% |
| **Map quality** | Rõ nét | Weak closure | Ceres tốt hơn rõ rệt |

**Test conditions:**
- Robot: AgileX LIMO
- LiDAR: EAI T-mini Pro
- Environment: Indoor lab
- Modification: g2o integration vào Cartographer bằng custom vertices + 3 edge types

### 6.2 Phân Tích

```
Tại sao Ceres tốt hơn g2o cho scan matching:

1. Auto-differentiation (Jet) → exact Jacobian
   vs g2o: thường dùng analytic hoặc numerical → error prone

2. Levenberg-Marquardt robust hơn cho cost landscape phức tạp
   vs g2o: dùng Gauss-Newton mặc định → có thể diverge

3. Bicubic interpolation → smooth cost surface
   → Ceres converge nhanh hơn (ít iterations)

4. Ceres designed cho general nonlinear least squares
   vs g2o: designed cho graph optimization → overhead cho scan matching
```

### 6.3 Ý Nghĩa cho Phenikaa-X

- **Ceres là lựa chọn đúng** cho scan matching — confirmed by benchmark
- Khi port C#: target performance là ~1-2ms per scan match (đạt được trong C++)
- Nếu C# port chậm hơn 10× → ~10-15ms → vẫn trong budget 100ms
- g2o không cần xem xét làm replacement

---

## 7. C# Port — Auto-Differentiation Strategy

### 7.1 Ba Options

#### Option A: Analytic Derivatives (viết tay)

```csharp
// Tính Jacobian thủ công cho scan matching cost

// Jacobian matrix: (N+3) residuals × 3 variables
// Mỗi scan point i:
//   ∂r_i/∂Δx = -w_occ × ∂M_smooth/∂x
//   ∂r_i/∂Δy = -w_occ × ∂M_smooth/∂y
//   ∂r_i/∂Δθ = -w_occ × (∂M_smooth/∂x × ∂px/∂Δθ + ∂M_smooth/∂y × ∂py/∂Δθ)
//
// Translation residuals:
//   ∂r_tx/∂Δx = w_trans,  ∂r_tx/∂Δy = 0,      ∂r_tx/∂Δθ = 0
//   ∂r_ty/∂Δx = 0,        ∂r_ty/∂Δy = w_trans, ∂r_ty/∂Δθ = 0
//
// Rotation residual:
//   ∂r_θ/∂Δx = 0,  ∂r_θ/∂Δy = 0,  ∂r_θ/∂Δθ = w_rot

// Cần implement:
// 1. Bicubic interpolation gradient: ∂M_smooth/∂x, ∂M_smooth/∂y
// 2. Transform Jacobian: ∂px/∂Δθ = -sin(Δθ)×hx - cos(Δθ)×hy
//                        ∂py/∂Δθ =  cos(Δθ)×hx - sin(Δθ)×hy
```

| Aspect | Đánh giá |
|--------|---------|
| **Performance** | Nhanh nhất — không overhead |
| **Correctness risk** | Cao — sai 1 dấu = scan matching fail |
| **Maintainability** | Thấp — mỗi thay đổi cost function cần update Jacobian |
| **Implementation effort** | Trung bình — cần derive + implement + verify |

#### Option B: Numerical Differentiation

```csharp
// Finite differences — đơn giản nhất

double ComputeJacobian(Func<double[], double> costFunc,
                       double[] pose, int varIndex, double h = 1e-7)
{
    double[] poseForward = (double[])pose.Clone();
    double[] poseBackward = (double[])pose.Clone();
    poseForward[varIndex] += h;
    poseBackward[varIndex] -= h;
    return (costFunc(poseForward) - costFunc(poseBackward)) / (2 * h);
}

// Cho mỗi residual r_i, tính 3 partial derivatives → 3 evaluations
// Total: (N+3) × 3 × 2 = 6(N+3) evaluations per iteration
// Với N=200 scan points → ~1200 evaluations → CHẬM
```

| Aspect | Đánh giá |
|--------|---------|
| **Performance** | Chậm — 6(N+3) evaluations mỗi iteration |
| **Correctness risk** | Thấp — nhưng sensitive to step size h |
| **Maintainability** | Cao — chỉ cần maintain cost function |
| **Implementation effort** | Thấp — generic, 1 lần implement cho mọi cost function |

#### Option C: AD Library cho .NET

```csharp
// Implement Jet-like type trong C#

public readonly struct Jet3  // 3 variables: Δx, Δy, Δθ
{
    public readonly double Value;
    public readonly double Dx;  // ∂/∂Δx
    public readonly double Dy;  // ∂/∂Δy
    public readonly double Dt;  // ∂/∂Δθ

    public static Jet3 operator +(Jet3 a, Jet3 b) =>
        new(a.Value + b.Value, a.Dx + b.Dx, a.Dy + b.Dy, a.Dt + b.Dt);

    public static Jet3 operator *(Jet3 a, Jet3 b) =>
        new(a.Value * b.Value,
            a.Dx * b.Value + a.Value * b.Dx,
            a.Dy * b.Value + a.Value * b.Dy,
            a.Dt * b.Value + a.Value * b.Dt);

    public static Jet3 Sin(Jet3 x) =>
        new(Math.Sin(x.Value),
            Math.Cos(x.Value) * x.Dx,
            Math.Cos(x.Value) * x.Dy,
            Math.Cos(x.Value) * x.Dt);

    public static Jet3 Cos(Jet3 x) =>
        new(Math.Cos(x.Value),
            -Math.Sin(x.Value) * x.Dx,
            -Math.Sin(x.Value) * x.Dy,
            -Math.Sin(x.Value) * x.Dt);
}

// Cost function viết generic — chạy với cả double và Jet3
// Tương tự C++ template nhưng qua interface hoặc source generators
```

| Aspect | Đánh giá |
|--------|---------|
| **Performance** | ~40% chậm hơn analytic (tương tự C++ Jet) |
| **Correctness risk** | Rất thấp — exact derivatives |
| **Maintainability** | Cao — thay đổi cost function → auto update derivatives |
| **Implementation effort** | Trung bình-Cao — cần Jet type + overloads + generic cost functor |

### 7.2 C# Specific Challenges

```
C++ Ceres:
  template <typename T>     ← compile-time polymorphism
  bool operator()(const T* pose, T* residual);
  → T = double cho evaluation
  → T = Jet<double,3> cho AD
  → ZERO runtime overhead

C# challenges:
  1. Không có template specialization → phải dùng generics hoặc interface
     → INumber<T> (.NET 7+) cho generic math operators
     → Nhưng virtual dispatch → overhead

  2. Struct Jet → value type (tốt cho perf)
     → Nhưng: boxing khi dùng với interface → heap allocation → GC

  3. Source Generators (.NET 6+) → generate specialized code
     → CostFunction<double> và CostFunction<Jet3> → no overhead
     → Implementation effort CAO

  4. Span<T> + stackalloc → avoid heap cho arrays nhỏ
     → Scan points array → stack nếu < 256 elements
```

### 7.3 Recommendation

```
Recommended Strategy cho Phenikaa-X:

Scan Matching (CeresScanMatcher):
  → Option A: Analytic derivatives
  → Lý do: Cost function ổn định (3 components, không thay đổi),
           3 biến → Jacobian nhỏ (dễ verify),
           chạy 10 lần/giây → performance critical

Pose Graph Optimization:
  → Option C: AD (Jet type) hoặc Option B: Numerical
  → Lý do: Cost function phức tạp hơn (Huber loss, nhiều constraint types),
           chạy ít hơn (mỗi vài giây) → performance ít critical,
           nhiều constraint types → analytic maintenance burden cao

Verification:
  → Implement CẢ analytic VÀ numerical cho scan matching
  → Chạy song song, so sánh Jacobian → phát hiện bug analytic
  → Khi verify xong → tắt numerical, chỉ dùng analytic (production)
```

### 7.4 Jacobian Matrix cho Scan Matching — Reference

```
Scan Matching Jacobian Matrix Structure:

Variables: ξ = [Δx, Δy, Δθ]  (3 columns)

Rows (N+3):
┌─────────────────────────────────────────────────────────┐
│ r₁:  -w × ∂M/∂x₁        -w × ∂M/∂y₁        -w × (∂M/∂x₁ × ∂px₁/∂θ + ∂M/∂y₁ × ∂py₁/∂θ) │  scan point 1
│ r₂:  -w × ∂M/∂x₂        -w × ∂M/∂y₂        -w × (∂M/∂x₂ × ∂px₂/∂θ + ∂M/∂y₂ × ∂py₂/∂θ) │  scan point 2
│ ...                                                                                          │
│ rₙ:  -w × ∂M/∂xₙ        -w × ∂M/∂yₙ        -w × ...                                      │  scan point N
│ ─────────────────────────────────────────────────────── │
│ r_tx: w_trans             0                   0         │  translation x
│ r_ty: 0                   w_trans             0         │  translation y
│ r_θ:  0                   0                   w_rot     │  rotation
└─────────────────────────────────────────────────────────┘

Trong đó:
  ∂M/∂xᵢ, ∂M/∂yᵢ = bicubic interpolation gradient tại scan point i
  ∂pxᵢ/∂θ = -sin(Δθ) × hᵢx - cos(Δθ) × hᵢy
  ∂pyᵢ/∂θ =  cos(Δθ) × hᵢx - sin(Δθ) × hᵢy
```

---

## Glossary

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Cost function** | Hàm đo "pose candidate tốt đến đâu". Sum of squared residuals. Ceres minimize cost function | Residual, Weights |
| **Residual** | Difference giữa observed và expected. r_i = 1 - M_smooth(transformed_point). Nhỏ = tốt | Cost function, Jacobian |
| **Weights** (w_occ, w_trans, w_rot) | Hệ số cân bằng 3 thành phần cost. Chỉ tỉ lệ tương đối có ý nghĩa | occupied_space_weight, translation_weight |
| **Bicubic interpolation** | Nội suy cubic trên 4×4 cells → probability grid liên tục + smooth gradient. Cần cho Ceres optimization | M_smooth, Grid, Gradient |
| **Jet type** | Dual number mở rộng cho N biến. Chứa value + N partial derivatives. Cơ chế automatic differentiation của Ceres | Auto-differentiation, Operator overloading |
| **Dual number** | a + bε với ε² = 0. Mang đồng thời giá trị và derivative. Nền tảng toán học của auto-differentiation | Jet, Chain rule |
| **Auto-differentiation (AD)** | Tính derivative exact bằng operator overloading trên dual numbers. Không cần derive thủ công, không xấp xỉ | Jet, Analytic, Numerical |
| **Levenberg-Marquardt (LM)** | Thuật toán optimization kết hợp Gauss-Newton (nhanh) + Gradient Descent (safe). λ tự điều chỉnh mỗi iteration | Convergence, λ parameter |
| **λ parameter** | Điều khiển blend giữa Gauss-Newton (λ nhỏ) và Gradient Descent (λ lớn). Tự tăng/giảm dựa trên cost change | Levenberg-Marquardt |
| **Hessian** | Ma trận đạo hàm bậc 2 của cost function. Tại minimum: H ≈ JᵀJ. Nghịch đảo ≈ covariance | Covariance, Jacobian |
| **Branch and bound** | Thuật toán tìm kiếm: evaluate ở resolution thấp → prune nhánh score thấp → refine nhánh tốt. Giảm search space 99%+ | FastCorrelativeScanMatcher, Precomputed grid |
| **Precomputed grid stack** | Multi-resolution pyramid: mỗi level chứa max value trong block. Cho phép upper bound nhanh cho branch and bound | branch_and_bound_depth, Resolution |
| **min_score** | Ngưỡng tối thiểu để FastCorrelativeScanMatcher chấp nhận match. Cân bằng false positive vs missed constraint | Constraint, Loop closure |
| **Analytic derivatives** | Tính Jacobian bằng tay theo công thức toán. Nhanh nhất nhưng dễ sai | Option A, Jacobian matrix |
| **Numerical differentiation** | f'(x) ≈ (f(x+h) - f(x-h))/2h. Đơn giản nhưng chậm và xấp xỉ | Option B, Step size h |

---

## Sources

- [Ceres Solver — Automatic Derivatives](http://ceres-solver.org/automatic_derivatives.html)
- [Ceres Solver — Modeling Non-linear Least Squares](http://ceres-solver.org/nnls_modeling.html)
- [Ceres Solver — Jet.h Source](https://github.com/ceres-solver/ceres-solver/blob/master/include/ceres/jet.h)
- [g2o vs. Ceres: Optimizing Scan Matching in Cartographer SLAM (Qiu et al., 2025)](https://arxiv.org/abs/2507.07142)
- [Cartographer Algorithm Walkthrough](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html)
- [Math.NET Numerics — LevenbergMarquardtMinimizer](https://numerics.mathdotnet.com/api/MathNet.Numerics.Optimization/LevenbergMarquardtMinimizer.htm)

---

> **Quay lại:** [Layer 2 — SLAM Building Blocks](slam-building-blocks.md) §Scan Matching | [Layer 4 — Runtime Pipeline](slam-runtime-pipeline.md) §CeresScanMatcher
> **Liên quan:** [Layer 4b — Localization Resilience](localization-resilience.md) §Confidence Signals (Ceres residual as signal)
