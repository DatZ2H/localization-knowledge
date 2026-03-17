# How SLAM Works: Algorithmic Building Blocks

> **Đối tượng:** Kỹ sư cơ điện tử và Software trong team AMR.
> **Mục tiêu:** Hiểu 5 building blocks thuật toán của SLAM — đủ để đọc Layer 3 (Cartographer deep dive) mà không bị "hổng" kiến thức nền.
> **Prerequisite:** Đã đọc [Layer 1 — Localization Fundamentals](fundamentals.md).
> **Đọc trong:** 25-30 phút.
> **Phiên bản:** 2026-03-16 | **Phenikaa-X context:** Cartographer C#/.NET 10, differential drive, 2D LiDAR + IMU + Encoders, sàn epoxy.

---

## Table of Contents

1. [SLAM Architecture — Frontend vs Backend](#1-slam-architecture--frontend-vs-backend)
2. [Scan Matching — Trái tim của Frontend](#2-scan-matching--trái-tim-của-frontend)
3. [Pose Graph Optimization — Backend](#3-pose-graph-optimization--backend)
4. [Sensor Fusion — EKF Prediction-Update Cycle](#4-sensor-fusion--ekf-prediction-update-cycle)
5. [Design Rationale — Tại sao Cartographer thiết kế như vậy](#5-design-rationale--tại-sao-cartographer-thiết-kế-như-vậy)
6. [Cartographer Modes vs AMCL](#6-cartographer-modes-vs-amcl)
7. [Prerequisite Test — Sẵn sàng cho Layer 3](#7-prerequisite-test--sẵn-sàng-cho-layer-3)
8. [Glossary](#8-glossary)

---

## 1. SLAM Architecture — Frontend vs Backend

Mọi hệ thống SLAM hiện đại — Cartographer, SLAM Toolbox, ORB-SLAM — đều chia thành 2 phần với vai trò rõ ràng:

```
SLAM Pipeline tổng quát:

  Sensor Data (LiDAR, IMU, Encoder)
        │
        ▼
  ┌─────────────────────────────────────┐
  │          FRONTEND (Local SLAM)       │
  │                                     │
  │  1. Input processing                │
  │     - Range filter (min/max)        │
  │     - Voxel downsampling            │
  │     - IMU integration               │
  │                                     │
  │  2. Scan matching                   │
  │     - Tìm transform tốt nhất       │
  │       khớp scan vào submap hiện tại │
  │                                     │
  │  3. Submap construction             │
  │     - Insert scan đã match          │
  │     - Tích lũy → occupancy grid     │
  │     - "Đóng băng" khi đủ scan       │
  │                                     │
  │  ⏱ PHẢI real-time: < 100ms/scan    │
  └──────────────┬──────────────────────┘
                 │ Pose estimates + submaps
                 ▼
  ┌─────────────────────────────────────┐
  │          BACKEND (Global SLAM)       │
  │                                     │
  │  1. Pose graph construction         │
  │     - Node = pose tại thời điểm t  │
  │     - Edge = constraint (odometry   │
  │       hoặc loop closure)            │
  │                                     │
  │  2. Loop closure detection          │
  │     - So sánh scan mới với submaps  │
  │       cũ → phát hiện quay lại      │
  │                                     │
  │  3. Global optimization             │
  │     - Nonlinear least squares       │
  │     - Phân bổ lại error toàn bộ    │
  │       trajectory                    │
  │                                     │
  │  ⏱ Chạy background thread          │
  └─────────────────────────────────────┘
```

### Tại sao tách Frontend / Backend

| Yêu cầu | Frontend | Backend |
|----------|----------|---------|
| **Tốc độ** | PHẢI < 100ms/scan (LiDAR 10Hz → scan mới mỗi 100ms) | Không cần real-time — chạy nền |
| **Scope** | Cục bộ — chỉ xử lý scan hiện tại vs submap gần nhất | Toàn cục — tối ưu toàn bộ trajectory |
| **Chấp nhận** | Drift cục bộ nhỏ (sẽ được backend sửa) | Tốn tính toán nhiều hơn |

Tách biệt này cho phép **modular**: thay đổi thuật toán scan matching không ảnh hưởng optimization backend, và ngược lại.

### Cartographer Frontend cụ thể

```
Cartographer Frontend:

  LiDAR scan mới
        │
        ▼
  Pose Extrapolator ← IMU data + Encoder data
  (dự đoán robot đã di chuyển thế nào
   trong 66-100ms kể từ scan trước)
        │
        ▼
  Initial guess (dx, dy, dθ)
        │
        ▼
  CeresScanMatcher
  (tối ưu hóa: khớp scan vào submap)
        │
        ▼
  Refined pose → Insert scan vào submap hiện tại
```

### Submap — Đơn vị bản đồ cục bộ

Thay vì duy trì 1 bản đồ lớn liên tục, Cartographer chia thành nhiều **submaps** nhỏ:

```
Submap lifecycle:

  Submap #1        Submap #2        Submap #3
  ┌──────┐        ┌──────┐        ┌──────┐
  │scan 1│        │scan 91│       │scan 181│
  │scan 2│        │scan 92│       │scan 182│
  │...   │        │...   │       │...    │
  │scan 90│       │scan 180│      │ (đang  │
  └──────┘        └──────┘       │  tạo)  │
  ĐÓNG BĂNG       ĐÓNG BĂNG       └──────┘

  Sau khi đóng băng:
  - Không cập nhật thêm scan
  - Trở thành "tham chiếu" cho scan matching
  - Tham gia vào pose graph optimization
```

**Tại sao dùng submaps:**
- Drift thấp trong phạm vi 1 submap (scan liên tiếp gần nhau → sai số nhỏ)
- Quản lý memory hiệu quả — submap không cần thiết có thể giải phóng
- Submaps mới overlap với submap cũ → tạo điều kiện cho loop closure

**Config quan trọng:** `submaps.num_range_data` — số scan trước khi submap đóng băng. Quá ít → submap nhỏ, nhiều constraints cần xử lý. Quá nhiều → drift trong 1 submap tăng.

---

## 2. Scan Matching — Trái tim của Frontend

**Bài toán:** Cho scan mới (tập điểm LiDAR) và submap hiện tại, tìm transform T = (dx, dy, dθ) sao cho khi áp dụng T cho scan, nó khớp tốt nhất với submap.

```
Scan matching — bài toán:

  Scan (từ vị trí mới)           Submap (bản đồ cục bộ)
     •  •  •                      ■ ■ ■
    •        •                   ■       ■
    •    •   •                   ■   ■   ■

  Tìm T = (dx, dy, dθ) sao cho:
    T(Scan) khớp Submap tốt nhất
```

Cartographer dùng 3 approach kết hợp. Hiểu từng cái giúp debug khi scan matching sai.

### 2.1 ICP (Iterative Closest Point) — Nền tảng khái niệm

ICP không được Cartographer dùng trực tiếp, nhưng hiểu ICP giúp hiểu tại sao Cartographer chọn approach khác.

**Ý tưởng:** Nếu biết điểm nào tương ứng điểm nào → tìm transform dễ. Nếu biết transform → tìm tương ứng dễ. ICP **luân phiên** cả hai:

```
ICP Algorithm:
  1. Khởi tạo: T₀ = initial guess (từ odometry)

  Lặp k = 1, 2, 3...:
    2. MATCH: Với mỗi điểm pᵢ trong scan,
       tìm điểm qᵢ gần nhất trong tham chiếu

    3. SOLVE: Tìm Tₖ tối ưu:
       minimize Σᵢ ‖Tₖ(pᵢ) - qᵢ‖²
       → Giải bằng SVD (closed-form, nhanh)

    4. UPDATE: Áp dụng Tₖ cho scan

    5. CHECK: Nếu Σ error < ε → DỪNG

  Output: T = T₁ × T₂ × ... × Tₖ
```

**Ví dụ số (2D, 3 điểm):**

```
Scan:       (0,0), (1,0), (0,1)
Tham chiếu: (0.5, 0.1), (1.5, 0.1), (0.5, 1.1)
Ground truth: T = dịch (0.5, 0.1), xoay 0°

Iteration 1:
  Match: (0,0)↔(0.5,0.1), (1,0)↔(1.5,0.1), (0,1)↔(0.5,1.1)
  Solve: T₁ = (0.5, 0.1, 0°)
  Error = 0 → DỪNG → hội tụ ngay (ví dụ đơn giản)
```

**Vấn đề QUAN TRỌNG — Local minimum:**

```
Cost function scan matching thường có nhiều "hố":

  Cost
  ▲
  │  ╲    ╱╲    ╱╲     ╱
  │   ╲  ╱  ╲  ╱  ╲   ╱
  │    ╲╱    ╲╱    ╲  ╱
  │     B     A     ╲╱
  │                  C
  └──────────────────────→ Transform
       A = global minimum (đáp án đúng)
       B, C = local minima (đáp án sai)

  ICP bắt đầu gần B → rơi vào B → SAI
  ICP bắt đầu gần A → hội tụ về A → ĐÚNG
```

ICP (và mọi gradient-based optimizer) chỉ tìm **local minimum** gần điểm xuất phát. Nếu initial guess xa đáp án đúng → kết quả sai. Đây là lý do Cartographer KHÔNG dùng ICP đơn lẻ.

### 2.2 Correlative Scan Matching — Robust bằng brute-force

**Ý tưởng:** Thay vì "leo dốc" từ 1 điểm, **thử TẤT CẢ** transform trong vùng tìm kiếm → chọn tốt nhất. Không bao giờ rơi vào local minimum (trong search window).

```
Correlative Scan Matching:
  1. Định nghĩa search window:
     dx ∈ [-W, +W],  dy ∈ [-W, +W],  dθ ∈ [-Θ, +Θ]
     Bước nhảy: Δx, Δy, Δθ

  2. Tạo lookup table từ submap:
     Với mỗi ô trong grid → precompute score

  3. Thử TẤT CẢ tổ hợp (dx, dy, dθ):
     Với mỗi T:
       score(T) = Σᵢ lookup_table[T(pᵢ)]
       → Đếm bao nhiêu điểm scan rơi vào ô occupied

  4. Output: T* = argmax score(T)
```

**Multi-resolution Branch and Bound — tăng tốc 10-100×:**

```
Thay vì thử mọi ô ở độ phân giải cao (chậm):

  Resolution thấp (ô 0.3m):
    Thử thô → loại vùng score thấp
        │
        ▼
  Resolution cao (ô 0.03m):
    Chỉ tìm kỹ trong vùng score cao

  Kết quả: chính xác + nhanh hơn brute-force thuần
```

**Trong Cartographer:**
- `FastCorrelativeScanMatcher` — dùng cho **loop closure** (backend), search window lớn
- `RealTimeCorrelativeScanMatcher` — dùng cho **frontend** khi odometry kém, cung cấp initial guess cho Ceres

**Ưu điểm:** Cực robust — tìm được global optimum trong search window.
**Nhược điểm:** Tốn CPU. Trong benchmark: Cartographer dùng 138% CPU (vs GMapping 52%) — phần lớn do correlative search.

### 2.3 Ceres Solver — Chính xác bằng optimization

**Ý tưởng:** Định nghĩa **cost function** đo "scan khớp submap tốt đến đâu", rồi dùng **gradient descent** tìm T tối thiểu hóa cost.

```
Ceres Scan Matching — Cost function:

  Cost(T) = w₁ × Σᵢ (1 - M_smooth(T(pᵢ)))²    ← scan khớp submap
          + w₂ × ‖translation(T) - t₀‖²          ← gần initial guess (translation)
          + w₃ × ‖rotation(T) - θ₀‖²             ← gần initial guess (rotation)

  Trong đó:
    M_smooth(x,y) = giá trị occupancy tại (x,y), NỘI SUY giữa các ô grid
                    (bicubic interpolation → liên tục, có đạo hàm)
    t₀, θ₀        = initial guess từ pose extrapolator
    w₁, w₂, w₃    = trọng số cấu hình:
                     occupied_space_weight, translation_weight, rotation_weight
```

Giải thích cost function:
- **Thành phần 1** (w₁): Mỗi điểm scan, tra submap xem ô đó có occupied không. Nếu occupied → `M_smooth ≈ 1` → `(1-1)² = 0` → cost thấp. Nếu free → `M_smooth ≈ 0` → `(1-0)² = 1` → cost cao.
- **Thành phần 2, 3** (w₂, w₃): "Phạt" nếu kết quả xa initial guess — ngăn optimizer "bay" quá xa khỏi vùng hợp lý.

**Optimization process (Levenberg-Marquardt):**

```
  1. Tính residual: r(T) = vector "khoảng cách" giữa scan và submap
  2. Tính Jacobian: J = ∂r/∂T  (đạo hàm: cost thay đổi thế nào khi T thay đổi)
  3. Giải update:   ΔT = -(J^T × J + λI)⁻¹ × J^T × r
     - λ nhỏ → bước lớn, nhanh (Gauss-Newton)
     - λ lớn → bước nhỏ, an toàn (Gradient Descent)
     - Levenberg-Marquardt tự điều chỉnh λ
  4. T ← T + ΔT
  5. Lặp cho đến hội tụ (thường 5-20 iterations)
```

**Tại sao Ceres cần initial guess tốt:** Giống ICP, Ceres chỉ tìm local minimum. Nếu initial guess xa → kết quả sai.

### 2.4 Pipeline kết hợp — Robust VÀ chính xác

```
Cartographer scan matching pipeline:

  Pose Extrapolator (IMU + encoder)
        │
        ▼
  Initial guess (thô — có thể sai vài cm/vài độ)
        │
        ▼
  [Tùy chọn] RealTimeCorrelativeScanMatcher
  (brute-force search → initial guess tốt hơn)
        │
        ▼
  CeresScanMatcher
  (optimization → kết quả chính xác sub-pixel)
        │
        ▼
  Refined pose

  Correlative = ROBUST (không sợ local minimum)
  Ceres       = CHÍNH XÁC (sub-pixel nhờ interpolation)
  Kết hợp     = robust VÀ chính xác
```

> **Phenikaa-X:** C# port cần replicate Ceres optimization. Điểm cần chú ý:
> - Ceres C++ dùng **auto-differentiation** (tự tính Jacobian). C# có thể cần tính tay hoặc dùng thư viện riêng.
> - Sai gradient → scan matching sai → map méo.
> - Trọng số `w₁, w₂, w₃` ảnh hưởng trực tiếp: trên sàn epoxy, nếu odometry kém → tăng `occupied_space_weight` (tin LiDAR hơn), giảm `translation_weight` / `rotation_weight` (bớt tin initial guess từ encoder).

---

## 3. Pose Graph Optimization — Backend

Frontend tạo ra chuỗi poses (vị trí robot tại mỗi thời điểm) với **drift tích lũy**. Backend tối ưu toàn bộ chuỗi để giảm thiểu tổng sai số.

### Cấu trúc pose graph

```
Pose Graph:

  Node = robot pose tại thời điểm t, hoặc submap origin
  Edge = constraint giữa 2 node, kèm uncertainty (covariance)

  Hai loại edge:
  ┌─────────────────────────────────────────────────┐
  │ 1. Odometry edge (sequential)                   │
  │    Node t → Node t+1                            │
  │    Từ: encoder/IMU                              │
  │    Uncertainty: cao (drift tích lũy)            │
  │                                                 │
  │ 2. Loop closure edge (non-sequential)           │
  │    Node t → Node t+k  (k >> 1)                  │
  │    Từ: scan matching (phát hiện quay lại)       │
  │    Uncertainty: thấp hơn (so sánh trực tiếp)   │
  └─────────────────────────────────────────────────┘

  Ví dụ graph:

    n1 ──odo──→ n2 ──odo──→ n3 ──odo──→ n4
    │                                      │
    └──────── loop closure ────────────────┘
    (phát hiện n4 gần n1 trên bản đồ)
```

### Nonlinear Least Squares — Bài toán tối ưu

```
Objective function:

  J(x) = Σ  eᵢⱼ^T × Ωᵢⱼ × eᵢⱼ
       edges

  Trong đó:
    x = {x₁, x₂, ..., xₙ}  — tất cả node poses cần tìm
    eᵢⱼ = "residual" — khác biệt giữa:
           measurement zᵢⱼ (đo được) và predicted xᵢ⁻¹ × xⱼ (tính từ poses)
    Ωᵢⱼ = information matrix (nghịch đảo covariance)
         — edge "tin cậy" hơn → Ωᵢⱼ lớn → weight cao hơn

  Minimize J(x) bằng Gauss-Newton hoặc Levenberg-Marquardt
  → x* = bộ poses consistent nhất với TẤT CẢ constraints
```

Đây là **cùng loại toán** với scan matching (§2.3) nhưng quy mô lớn hơn — thay vì tối ưu 1 transform (3 biến: dx, dy, dθ), tối ưu hàng trăm đến hàng nghìn poses.

### Loop Closure — Cơ chế sửa sai lùi lại

Loop closure là cơ chế **duy nhất** sửa sai tích lũy retroactively (ngược thời gian).

```
TRƯỚC loop closure:

  n1 ──→ n2 ──→ n3 ──→ n4 ──→ n5
  │                              │
  Vị trí thực: n5 gần n1        │
  Odometry nghĩ: n5 xa n1      │
  (vì drift tích lũy qua n2→n3→n4)

SAU loop closure:

  1. Scan matching phát hiện: scan tại n5 khớp submap chứa n1
  2. Thêm edge n1↔n5 với ΔT nhỏ (chứng minh chúng gần nhau)
  3. Re-optimize pose graph:
     - Constraint mới mâu thuẫn với chuỗi odometry cũ
     - Solver PHÂN BỔ error cho TẤT CẢ edge n1→n2→...→n5
     - Mỗi node dịch chuyển MỘT ÍT → tổng thể consistent

  Kết quả: toàn bộ trajectory được sửa, không chỉ n5
```

**Cartographer loop closure cụ thể:**
- Detection: `FastCorrelativeScanMatcher` (branch and bound) tìm match giữa scan mới và submaps cũ
- Nếu score > `min_score` → Ceres refinement → thêm constraint vào pose graph
- Tần suất optimize: mỗi `optimize_every_n_nodes` nodes
- `huber_scale`: giảm ảnh hưởng của outlier (false loop closure) — nếu residual lớn bất thường, giảm weight thay vì tin hoàn toàn

### Particle Filter vs Graph-based — So sánh paradigm

Đây KHÔNG phải so sánh để chọn (team đã chọn Cartographer). Mục đích: hiểu **tại sao** graph-based được ưu tiên cho SLAM hiện đại.

| Tiêu chí | Particle Filter (GMapping) | Graph-based (Cartographer) |
|----------|---------------------------|---------------------------|
| **Biểu diễn** | Mỗi particle = 1 trajectory + 1 map | Pose graph: nodes + edges |
| **Memory** | Cao — N particles × map size (benchmark: 194 MB) | Thấp hơn — 1 graph + submaps (157 MB) |
| **Loop closure** | Khó — phải có particle gần vị trí đúng | Tự nhiên — thêm edge + re-optimize |
| **Map accuracy** | 15 cm mean error | **5.5 cm** mean error (~3× tốt hơn) |
| **CPU** | 52% (nhẹ hơn) | 138% (nặng hơn — do correlative search) |
| **Scalability** | Kém — particle explosion cho map lớn | Tốt — sparse graph |

Graph-based SLAM đánh đổi **CPU cao hơn** lấy **accuracy cao hơn, memory thấp hơn, loop closure tự nhiên hơn**. Với nhà máy lớn (hàng nghìn m²), graph-based scale tốt hơn đáng kể.

---

## 4. Sensor Fusion — EKF Prediction-Update Cycle

Robot có nhiều sensor (LiDAR 10-15Hz, IMU 100-1000Hz, encoder 50-100Hz) — tần số khác nhau, noise khác nhau. **Extended Kalman Filter (EKF)** là "keo dán" kết hợp chúng thành 1 ước lượng pose tối ưu.

### Prediction-Update — 2 bước lặp liên tục

```
EKF Prediction-Update Cycle:

  ┌────────────────────────────────────────────────────┐
  │  PREDICTION — "đoán trước"                          │
  │                                                    │
  │  Input: trạng thái trước x̂_{t-1}, điều khiển u_t  │
  │                                                    │
  │  x̂⁻ = f(x̂_{t-1}, u_t)       ← motion model       │
  │  P⁻ = F × P_{t-1} × F^T + Q  ← covariance TĂNG   │
  │                                                    │
  │  f = motion model (differential drive kinematics)  │
  │  F = Jacobian của f                               │
  │  Q = process noise (bất định motor/sàn)           │
  │                                                    │
  │  → Ước lượng mới nhưng KÉM CHẮC CHẮN hơn         │
  │    (P⁻ lớn hơn P_{t-1})                           │
  └────────────────────┬───────────────────────────────┘
                       │
                       ▼
  ┌────────────────────────────────────────────────────┐
  │  UPDATE — "sửa bằng sensor"                        │
  │                                                    │
  │  Input: measurement z_t (LiDAR/IMU/encoder)        │
  │                                                    │
  │  K = P⁻ × H^T × (H × P⁻ × H^T + R)⁻¹            │
  │      └── Kalman Gain: "tin sensor hay prediction?" │
  │                                                    │
  │  x̂ = x̂⁻ + K × (z_t - h(x̂⁻))                     │
  │       └── sửa prediction bằng "innovation"        │
  │                                                    │
  │  P = (I - K × H) × P⁻             ← covariance GIẢM │
  │                                                    │
  │  h = observation model ("nếu ở đây, sensor đo gì?")│
  │  R = measurement noise (bất định sensor)           │
  │                                                    │
  │  → Ước lượng CHẮC CHẮN HƠN (P nhỏ hơn P⁻)       │
  └────────────────────────────────────────────────────┘
```

### Kalman Gain — "Tin ai hơn"

Đây là ý tưởng cốt lõi của EKF. Kalman Gain K quyết định ước lượng cuối cùng nghiêng về sensor hay prediction:

```
K = P⁻ × H^T / (H × P⁻ × H^T + R)

Trường hợp 1: R nhỏ (sensor chính xác)
  → K LỚN → "Tin sensor hơn prediction"
  → x̂ dịch nhiều về phía measurement

Trường hợp 2: R lớn (sensor noise cao)
  → K NHỎ → "Tin prediction hơn sensor"
  → x̂ giữ gần prediction

Trường hợp 3: P⁻ lớn (prediction bất định cao)
  → K LỚN → "Prediction không chắc, tin sensor"
```

### Ví dụ sàn epoxy — Covariance quyết định fusion

```
Sensor stack Phenikaa-X qua EKF:

  Encoder:  R_encoder = LỚN (wheel slip trên epoxy)
            → K_encoder NHỎ → EKF gần như BỎ QUA encoder

  IMU:      R_imu = TRUNG BÌNH (tốt ngắn hạn, drift dài hạn)
            → K_imu VỪA → EKF dùng IMU cho theta (góc)

  LiDAR:    R_lidar = NHỎ (scan matching trên tường/kệ)
            → K_lidar LỚN → EKF tin LiDAR nhất

  Kết quả fusion:
    Vị trí (x, y) ← chủ yếu từ LiDAR scan matching
    Hướng (θ)     ← IMU chính, LiDAR sửa drift dài hạn
    Encoder       ← chỉ bổ sung khi LiDAR/IMU chưa có data mới
```

### Ví dụ số — 1D position fusion

Bài toán đơn giản để thấy EKF hoạt động thế nào. Vị trí thật của robot: x = 10.0 m.

```
  Prediction (từ encoder): x̂⁻ = 10.3m, P⁻ = 0.5 m²
    (encoder nghĩ đi thêm 0.3m, nhưng không chắc — epoxy trượt)

  Measurement (từ LiDAR):  z = 9.9m, R = 0.1 m²
    (LiDAR đo gần 10m, khá chắc)

  Kalman Gain: K = 0.5 / (0.5 + 0.1) = 0.833
    → Tin LiDAR 83%, tin prediction 17%

  Update: x̂ = 10.3 + 0.833 × (9.9 - 10.3)
            = 10.3 - 0.333
            = 9.967 m  ← gần ground truth 10.0!

  Updated P = (1 - 0.833) × 0.5 = 0.083 m²
    → Bất định GIẢM mạnh (từ 0.5 → 0.083)
```

Quan sát: LiDAR đo 9.9m (sai 0.1m), encoder đo 10.3m (sai 0.3m). Kết hợp cho 9.967m — **sai chỉ 0.033m**, tốt hơn cả hai sensor riêng lẻ.

### Pose Extrapolator — Cầu nối sang Layer 3

Cartographer không dùng EKF đầy đủ mà dùng **pose extrapolator** — đơn giản hơn, cùng nguyên lý:

- **Giữa 2 LiDAR scan** (66-100ms): pose extrapolator dùng IMU gravity + angular velocity + encoder displacement để dự đoán robot đã di chuyển thế nào
- **Khi LiDAR scan mới đến**: pose extrapolator cung cấp **initial guess** cho CeresScanMatcher
- Chất lượng initial guess ảnh hưởng trực tiếp: guess tốt → Ceres hội tụ nhanh, ít iteration. Guess kém → Ceres cần nhiều iteration hơn → risk vượt real-time constraint

> **Phenikaa-X:** Trên sàn epoxy, cần config pose extrapolator để **giảm trust encoder** (`odometry_motion_model.noise` lớn), **tăng trust IMU**. Nếu initial guess sai nhiều → CeresScanMatcher phải "sửa" nhiều → tốn thời gian → có thể vượt 100ms/scan.

---

## 5. Design Rationale — Tại sao Cartographer thiết kế như vậy

Mỗi thành phần của Cartographer giải quyết 1 vấn đề cụ thể. Hiểu rationale giúp team biết tại sao parameter nào ảnh hưởng phần nào.

| Vấn đề | Giải pháp Cartographer | Tại sao không dùng cách khác |
|--------|----------------------|------------------------------|
| Scan matching cần robust với initial guess kém | Correlative (brute-force) → initial guess | ICP/Ceres rơi vào local minimum |
| Scan matching cần sub-pixel accuracy | Ceres + bicubic interpolation | Correlative chỉ chính xác đến grid resolution |
| Drift tích lũy | Pose graph + loop closure | Particle filter tốn memory, loop closure khó |
| Real-time constraint (< 100ms) | Tách local/global SLAM | 1 thread → global optimization block scan matching |
| Memory management cho map lớn | Submaps → đóng băng → ghép | 1 map lớn liên tục cập nhật → fragmentation |
| False loop closure gây map méo | Huber loss + min_score threshold | Hard threshold mất information |
| Multi-sensor bất đồng bộ | Pose extrapolator (IMU+encoder) | Chờ sync → mất data, tăng latency |

### So sánh ngắn với paradigm khác

```
GMapping (Particle Filter):
  + Nhẹ CPU, đơn giản implement
  + Tốt cho map nhỏ-trung bình
  - Mỗi particle mang 1 bản đồ → memory explosion với map lớn
  - Loop closure khó: cần particle ở đúng vị trí
  - Accuracy: 15cm mean error
  → Phù hợp: robot nhỏ, map phòng/tầng đơn

SLAM Toolbox (Graph-based, lifelong):
  + Cùng paradigm graph-based như Cartographer
  + Actively maintained (Steve Macenski, Nav2)
  + Hỗ trợ "lifelong SLAM" — cập nhật map qua thời gian
  - Ít benchmark trực tiếp với Cartographer
  → Phù hợp: project mới, dùng ROS2 native

Cartographer (Graph-based, submap):
  + Accuracy cao nhất trong benchmark (5.5cm)
  + Robust (Ceres + correlative combo)
  + 2D và 3D support
  - Không còn actively maintained bởi Google
  - Phức tạp nhất — nhiều parameter
  - CPU cao hơn (correlative search)
  → Phù hợp: cần accuracy, team có khả năng tune,
    hoặc đã invest (như Phenikaa-X C# port)
```

> **Phenikaa-X:** Team đã port Cartographer sang C# → quyết định hợp lý. Thuật toán vẫn sound, chỉ cần hiểu đủ sâu để debug/tune C# port. Trạng thái maintenance của Google không ảnh hưởng trực tiếp vì team tự maintain C# codebase.

---

## 6. Cartographer Modes vs AMCL

Phần này làm rõ sự nhầm lẫn phổ biến: Cartographer SLAM mode, Cartographer Pure Localization mode, và AMCL — **3 chế độ hoạt động khác nhau**, không phải 3 thuật toán cạnh tranh.

### 2 giai đoạn vận hành AMR

```
Vòng đời vận hành AMR:

  Giai đoạn 1: MAPPING
  ─────────────────────────────────────
    Robot chạy qua toàn bộ khu vực lần đầu
    Input:  sensor data (LiDAR, IMU, encoder)
    Output: bản đồ (.pbstream)
    Dùng:   Cartographer SLAM mode

  Giai đoạn 2: LOCALIZATION (vận hành hàng ngày)
  ─────────────────────────────────────
    Bản đồ đã có, robot cần biết mình ở đâu
    Input:  sensor data + bản đồ
    Output: pose (x, y, θ) liên tục
    Dùng:   Cartographer Pure Localization HOẶC AMCL
```

Điểm mấu chốt: **Cartographer SLAM và Cartographer Pure Localization là 2 chế độ CỦA CÙNG 1 phần mềm**. AMCL là **phần mềm khác hoàn toàn**.

### Cartographer SLAM Mode — Xây bản đồ

```
  Sensor Data → Frontend (scan matching → submap MỚI liên tục)
             → Backend (loop closure + pose graph optimization)
  Output: .pbstream (submaps + pose graph + trajectory)

  Đặc điểm:
  - Tạo submap mới liên tục
  - Pose graph TĂNG liên tục
  - CPU + Memory: CAO, tăng theo diện tích
  - Khi: triển khai mới, cập nhật bản đồ
```

### Cartographer Pure Localization Mode — Định vị trên bản đồ có sẵn

```
  Load .pbstream → Frozen Trajectory (N submaps đã đóng băng, KHÔNG thay đổi)
  Sensor Data → Frontend (scan matching → submap mới, SLIDING WINDOW)
             → Backend (match scan mới vs frozen submaps → optimize)
  Output: pose (x, y, θ) liên tục

  Đặc điểm:
  - Frozen trajectory KHÔNG thay đổi
  - Sliding window: chỉ giữ max_submaps_to_keep submaps mới (thường 3)
    → submap cũ nhất bị XÓA → memory KHÔNG TĂNG
  - Vẫn chạy SLAM pipeline nhưng scope nhỏ hơn
```

> [!IMPORTANT]
> **CPU có thể CAO HƠN SLAM mode** — điểm bất ngờ. Trong Pure Localization, hệ thống phải match scan mới với **toàn bộ frozen submaps** (map lớn → search scope lớn). Trong SLAM mode, loop closure chỉ search vùng lân cận. Giảm bằng: `global_sampling_ratio` thấp, `global_constraint_search_after_n_seconds` cao.

### AMCL — Thuật toán hoàn toàn khác

```
  Load occupancy grid map (.pgm/.yaml — KHÔNG phải .pbstream)
  Sensor Data → Particle Filter:
    1. PREDICT: di chuyển particles theo motion model (odometry)
    2. WEIGHT:  so sánh scan thực vs scan dự đoán tại mỗi particle
    3. RESAMPLE: loại particle weight thấp, nhân bản weight cao
    4. ESTIMATE: trung bình có trọng số → pose output

  Đặc điểm:
  - Thuật toán hoàn toàn khác — particle filter, không optimization
  - Input bản đồ khác — .pgm, KHÔNG đọc .pbstream
  - Nhẹ hơn nhiều — không Ceres, không pose graph
  - Kidnapped robot recovery TỐT — random particle injection
  - Chỉ 1 LiDAR, không hỗ trợ depth camera
```

### Bảng so sánh tổng hợp

| Tiêu chí | Cartographer SLAM | Cartographer Pure Loc | AMCL |
|----------|-------------------|----------------------|------|
| **Mục đích** | Tạo map + localize | Localize trên map có sẵn | Localize trên map có sẵn |
| **Input map** | Không cần | .pbstream | .pgm/.yaml |
| **Thuật toán** | Scan matching + pose graph | Scan matching vs frozen submaps | Particle filter |
| **Tạo submap mới** | Liên tục | Sliding window (giữ 3) | Không |
| **Cập nhật map** | Có | Không | Không |
| **Memory** | Tăng theo map | Ổn định (trimmer) | Ổn định (particles) |
| **CPU** | Cao | Cao (có thể hơn SLAM!) | **Thấp nhất** |
| **Kidnapped robot** | Phát hiện qua global search | Global constraint search | **Tốt** — particle injection |
| **Multi-LiDAR** | Có | Có | Không |
| **Accuracy** | Cao nhất | Cao (≈ SLAM) | Tốt (kém hơn ~3×) |
| **Khi nào dùng** | Tạo map lần đầu | Vận hành (cùng codebase SLAM) | Vận hành (muốn nhẹ + đơn giản) |

### Khi nào dùng gì — Decision tree

```
Đã có bản đồ chưa?
│
├── CHƯA → Cartographer SLAM mode
│           Output: .pbstream
│
└── ĐÃ CÓ → Robot cần gì?
              │
              ├── Nhẹ CPU, đơn giản, 1 LiDAR
              │   → AMCL (cần convert .pbstream → .pgm)
              │
              ├── Multi-LiDAR / depth camera
              │   → Cartographer Pure Localization
              │
              ├── Cùng codebase với SLAM (ví dụ: C# port)
              │   → Cartographer Pure Localization
              │
              └── Kidnapped robot là ưu tiên
                  → AMCL (recovery tốt nhất)
```

> **Phenikaa-X:** Team đã port Cartographer sang C# → **Cartographer Pure Localization** là lựa chọn tự nhiên cho vận hành. Nếu muốn AMCL → phải port riêng (thuật toán hoàn toàn khác, effort lớn). Nếu CPU là vấn đề → tune `global_sampling_ratio` trước khi xem xét AMCL.

---

## 7. Prerequisite Test — Sẵn sàng cho Layer 3

Bảng kiểm tra: mọi concept Layer 3 (Cartographer deep dive) sẽ cần đều đã được cover.

| Khi Layer 3 nói... | Layer 2 đã giải thích | Section |
|---|---|---|
| "Ceres Solver cho scan matching" | Cost function, gradient descent, Levenberg-Marquardt, local minimum | §2.3 |
| "Global SLAM tối ưu pose graph" | Nonlinear least squares, node/edge/constraint, objective function | §3 |
| "Loop closure thêm constraint" | Thêm edge → re-optimize → phân bổ error toàn bộ trajectory | §3 |
| "FastCorrelativeScanMatcher" | Correlative scan matching, brute-force, multi-resolution branch and bound | §2.2 |
| "Pose extrapolator fuse IMU + encoder" | EKF prediction-update, covariance = trust, sensor fusion | §4 |
| "Giảm noise param trên sàn epoxy" | Noise/covariance → EKF trust → weight trong fusion | §4 |
| "Correlative → Ceres pipeline" | Correlative = robust initial guess, Ceres = precise refinement | §2.4 |
| "Submap đóng băng, num_range_data" | Submap lifecycle, đóng băng khi đủ scan | §1 |
| "optimize_every_n_nodes" | Frontend/backend separation, batch optimization | §1, §3 |
| "Huber loss, min_score" | Outlier handling, loop closure quality threshold | §3 |

---

## 8. Glossary

Thuật ngữ mới trong Layer 2, bổ sung [Glossary Layer 1](fundamentals.md#8-glossary).

### Scan Matching

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **ICP** (Iterative Closest Point) | Luân phiên: tìm cặp điểm gần nhất → tìm transform tối ưu → lặp. Nhạy initial guess | Scan matching, Local minimum |
| **Correlative scan matching** | Thử mọi transform trong search window, chọn tốt nhất. Brute-force nhưng robust | FastCorrelativeScanMatcher, Branch and bound |
| **Branch and bound** | Multi-resolution search: thử thô → loại vùng tệ → tìm kỹ vùng tốt. Tăng tốc correlative 10-100× | Correlative, FastCorrelativeScanMatcher |
| **Ceres Solver** | Thư viện nonlinear optimization (Google). Minimize cost function bằng Levenberg-Marquardt | CeresScanMatcher, Auto-differentiation |
| **Cost function** | Hàm đo "scan khớp submap tốt đến đâu". Bao gồm: match quality + khoảng cách với initial guess | Ceres, Occupied space weight |
| **Local minimum** | Điểm cost thấp hơn xung quanh nhưng KHÔNG phải thấp nhất toàn cục. ICP/Ceres có thể mắc kẹt | Initial guess, Correlative |
| **Initial guess** | Ước lượng transform ban đầu (từ odometry/correlative) trước khi optimization. Chất lượng initial guess quyết định Ceres có hội tụ đúng không | Pose extrapolator, CeresScanMatcher |

### Pose Graph

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Information matrix** (Ωᵢⱼ) | Nghịch đảo covariance. Edge tin cậy → Ω lớn → weight cao trong optimization | Pose graph, Covariance |
| **Residual** (eᵢⱼ) | Khác biệt giữa measurement và predicted từ poses hiện tại. Optimization minimize tổng residual | Least squares, Cost function |
| **Huber loss** | Giảm ảnh hưởng outlier: residual nhỏ → squared penalty, residual lớn → linear penalty. Bảo vệ pose graph khỏi false loop closure | huber_scale, Outlier |
| **Levenberg-Marquardt** | Thuật toán optimization kết hợp Gauss-Newton (nhanh) + Gradient Descent (an toàn). Tự điều chỉnh chiến lược mỗi iteration | Ceres, Nonlinear least squares |

### Sensor Fusion

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Kalman Gain** (K) | Hệ số quyết định "tin sensor hay prediction". K lớn → tin sensor. K nhỏ → tin prediction | EKF, Covariance, R |
| **Innovation** | z - h(x̂⁻) — khác biệt giữa measurement thực và measurement dự đoán. Lượng thông tin mới sensor mang lại | EKF Update, Kalman Gain |
| **Process noise** (Q) | Bất định trong motion model (trượt bánh, sai số motor). Q lớn → prediction kém chắc → tin sensor hơn | EKF Prediction, Sàn epoxy |
| **Measurement noise** (R) | Bất định trong measurement (sensor noise). R lớn → sensor kém → tin prediction hơn | EKF Update, Kalman Gain |
| **Pose extrapolator** | Module Cartographer dự đoán pose giữa 2 LiDAR scan dùng IMU + encoder. Cung cấp initial guess cho CeresScanMatcher | Sensor fusion, Initial guess |

### Architecture

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Frontend** (Local SLAM) | Xử lý real-time: scan matching + submap construction. Phải < 100ms/scan | Backend, Real-time constraint |
| **Backend** (Global SLAM) | Chạy background: pose graph optimization + loop closure. Không cần real-time | Frontend, Loop closure |
| **Frozen trajectory** | Trajectory + submaps đã lưu (.pbstream), không thay đổi. Dùng trong Pure Localization mode | Pure Localization, .pbstream |
| **PureLocalizationTrimmer** | Module giữ sliding window submaps mới (thường 3), xóa cũ nhất → memory ổn định | Pure Localization, max_submaps_to_keep |

---

> **Đọc tiếp:** Layer 3 — [SLAM Implementation: Cartographer & SLAM Toolbox](slam-implementation.md) (config parameters, tuning methodology, troubleshooting)
> **Đọc tiếp:** Layer 4 — [SLAM Runtime Pipeline](slam-runtime-pipeline.md) (sensor sync, threading, submap lifecycle) | Layer 5 — [Ceres Optimization](ceres-optimization.md) (cost function math, auto-differentiation, C# port)
> **Quay lại:** Layer 1 — [Localization Fundamentals](fundamentals.md) (concepts cơ bản, sensors, map types)
