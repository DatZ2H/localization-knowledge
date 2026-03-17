# SLAM Implementation: Cartographer & SLAM Toolbox

> **Đối tượng:** Team Software (maintain/debug C# port) và BA/Solution (hiểu tuning workflow).
> **Mục tiêu:** Practical guide — đọc xong biết tune parameter nào, debug issue nào, và hiểu trade-off khi port C#.
> **Prerequisite:** Đã đọc [Layer 2 — SLAM Building Blocks](slam-building-blocks.md).
> **Đọc trong:** 30-40 phút.
> **Phiên bản:** 2026-03-16 | **Phenikaa-X context:** Cartographer C#/.NET, differential drive, 2D LiDAR + IMU + Encoders, sàn epoxy.

---

## Table of Contents

1. [Architecture → Config Mapping](#1-architecture--config-mapping)
2. [Configuration Reference](#2-configuration-reference)
3. [Tuning Methodology](#3-tuning-methodology)
4. [C# Port Guide](#4-c-port-guide)
5. [SLAM Toolbox Comparison](#5-slam-toolbox-comparison)
6. [Troubleshooting](#6-troubleshooting)
7. [Glossary — Parameters](#7-glossary--parameters)

---

## 1. Architecture → Config Mapping

Nhắc lại pipeline từ Layer 2, lần này gắn config file và parameter group vào từng component:

```
Cartographer Pipeline — Config Mapping:

  Sensor Data
      │
      ▼
  ┌─────────────────────────────────────────────────┐
  │  LOCAL SLAM  (trajectory_builder_2d)             │
  │                                                  │
  │  Range Processing ──→ min_range, max_range,      │
  │                       voxel_filter_size,          │
  │                       adaptive_voxel_filter.*     │
  │                                                  │
  │  Pose Extrapolator ──→ use_imu_data,             │
  │  (IMU + Encoder)       imu_gravity_time_constant,│
  │                        pose_extrapolator.*        │
  │                                                  │
  │  [Optional] RealTimeCorrelativeScanMatcher       │
  │  ──→ use_online_correlative_scan_matching,       │
  │      real_time_correlative_scan_matcher.*         │
  │                                                  │
  │  CeresScanMatcher ──→ ceres_scan_matcher.*       │
  │  (occupied_space_weight, translation_weight,     │
  │   rotation_weight)                               │
  │                                                  │
  │  Submap Construction ──→ submaps.*               │
  │  (num_range_data, resolution, hit/miss prob)     │
  │                                                  │
  │  Motion Filter ──→ motion_filter.*               │
  └──────────────────────┬──────────────────────────┘
                         │
                         ▼
  ┌─────────────────────────────────────────────────┐
  │  GLOBAL SLAM  (pose_graph)                       │
  │                                                  │
  │  Scheduling ──→ optimize_every_n_nodes           │
  │                                                  │
  │  Constraint Builder ──→ constraint_builder.*     │
  │  (sampling_ratio, min_score,                     │
  │   fast_correlative_scan_matcher.*)               │
  │                                                  │
  │  Optimization ──→ optimization_problem.*         │
  │  (huber_scale, odometry_*_weight,                │
  │   local_slam_pose_*_weight)                      │
  │                                                  │
  │  Pure Localization ──→ global_sampling_ratio,    │
  │  global_constraint_search_after_n_seconds        │
  └─────────────────────────────────────────────────┘
```

Mỗi section dưới đây sẽ reference lại diagram này — khi tune parameter, biết nó nằm ở component nào giúp hiểu side effect.

---

## 2. Configuration Reference

Cartographer config chia thành 2 file: `trajectory_builder_2d` (Local SLAM) và `pose_graph` (Global SLAM). C# port cần map 1:1 tất cả parameters.

### 2.1 Local SLAM — trajectory_builder_2d

#### Range Data Processing

| Parameter | Default | Mô tả | Tuning |
|-----------|---------|-------|--------|
| `min_range` | 0. | Khoảng cách tối thiểu LiDAR chấp nhận | Set theo spec LiDAR — loại bỏ self-reflection từ robot body |
| `max_range` | 30. | Khoảng cách tối đa chấp nhận | Giảm nếu data xa bị noisy. Ảnh hưởng map size |
| `missing_data_ray_length` | 5. | Thay range > max_range bằng giá trị này | Chèn "free space" rays — giúp map biết khu vực trống |
| `num_accumulated_range_data` | 1 | Số scan tích lũy trước khi xử lý | >1 = gom batch. Tăng density nhưng tăng latency |
| `voxel_filter_size` | 0.025 | Kích thước voxel (m) cho downsampling | Tăng → ít điểm → nhanh hơn nhưng kém chính xác |

#### Adaptive Voxel Filter

| Parameter | Default | Mô tả |
|-----------|---------|-------|
| `adaptive_voxel_filter.max_length` | 0.5 | Kích thước voxel tối đa |
| `adaptive_voxel_filter.min_num_points` | 200 | Số điểm tối thiểu sau filter |
| `adaptive_voxel_filter.max_range` | 50. | Range tối đa xét |

#### IMU

| Parameter | Default | Mô tả | Phenikaa-X |
|-----------|---------|-------|------------|
| `use_imu_data` | true | Bật/tắt IMU | **true** — cần thiết trên sàn epoxy vì encoder drift theta nhanh |
| `imu_gravity_time_constant` | 10. | Thời gian (s) quan sát trọng lực | Giảm nếu robot rung nhiều. Tăng nếu cần ổn định hơn |

#### CeresScanMatcher — Trái tim scan matching

| Parameter | Default | Mô tả | Phenikaa-X |
|-----------|---------|-------|------------|
| `occupied_space_weight` | 1. | Weight cho match quality (scan khớp submap) | **Tăng 10-20** → tin LiDAR hơn |
| `translation_weight` | 10. | Weight cho translation prior | **Giảm 1-5** → cho scan matcher sửa nhiều hơn |
| `rotation_weight` | 40. | Weight cho rotation prior | **Giảm 5-10** → encoder rotation không tin cậy khi wheel slip |
| `ceres_solver_options.max_num_iterations` | 20 | Iterations tối đa | Tăng nếu cần accuracy, giảm cho speed |
| `ceres_solver_options.num_threads` | 1 | Threads cho Ceres | Tăng nếu CPU đủ |
| `ceres_solver_options.use_nonmonotonic_steps` | false | Cho phép cost tăng tạm để thoát local minimum | true có thể giúp trong environment phức tạp |

> [!IMPORTANT]
> **Weights là dimensionless — chỉ tỉ lệ tương đối mới có ý nghĩa.** Double tất cả weights = không thay đổi gì. Khi tune xong nên normalize.

#### Pose Extrapolator — Initial guess generation

| Parameter | Default | Mô tả | Phenikaa-X |
|-----------|---------|-------|------------|
| `pose_extrapolator.use_imu_based` | false | Dùng IMU-based thay vì constant velocity | Thử **true** nếu có IMU tốt |
| `imu_based.imu_acceleration_weight` | 1. | Weight IMU acceleration | **Tăng** trên sàn epoxy |
| `imu_based.imu_rotation_weight` | 1. | Weight IMU rotation | **Tăng** trên sàn epoxy |
| `imu_based.odometry_translation_weight` | 1. | Weight encoder translation | **Giảm** trên sàn epoxy |
| `imu_based.odometry_rotation_weight` | 1. | Weight encoder rotation | **Giảm mạnh** trên sàn epoxy |

> [!TIP]
> `pose_extrapolator.imu_based` mode cho phép tune trust giữa IMU và encoder **trực tiếp trong pose extrapolator** — đây là nơi kiểm soát initial guess quality. Trên sàn epoxy, tăng IMU weights + giảm odometry weights ở đây cải thiện scan matching đáng kể.

#### RealTimeCorrelativeScanMatcher — Fallback robust

| Parameter | Default | Mô tả |
|-----------|---------|-------|
| `use_online_correlative_scan_matching` | false | Bật correlative trước Ceres |
| `linear_search_window` | 0.1 | Search window tịnh tiến (m) |
| `angular_search_window` | 0.349 (~20°) | Search window xoay (rad) |
| `translation_delta_cost_weight` | 1e-1 | Weight phạt translation xa |
| `rotation_delta_cost_weight` | 1e-1 | Weight phạt rotation xa |

> [!NOTE]
> **Khi nào bật:** Không có IMU, odometry rất kém, hoặc map méo cục bộ dù đã tune Ceres. Bật = robust hơn nhưng **CPU tăng đáng kể**.

#### Motion Filter — Tránh insert scan thừa

| Parameter | Default | Mô tả |
|-----------|---------|-------|
| `max_time_seconds` | 5. | Thời gian tối đa giữa 2 scan insert |
| `max_distance_meters` | 0.2 | Khoảng cách tối thiểu để insert scan mới |
| `max_angle_radians` | 0.0175 (~1°) | Góc quay tối thiểu để insert |

#### Submaps — Đơn vị bản đồ cục bộ

| Parameter | Default | Mô tả | Tuning |
|-----------|---------|-------|--------|
| `num_range_data` | 90 | Số scan trước khi submap đóng băng | Giảm → submap nhỏ, ít drift nhưng nhiều constraints |
| `grid_options_2d.resolution` | 0.05 | Kích thước ô grid (m) | 5cm là standard. Giảm → chính xác hơn, tốn memory + CPU |
| `hit_probability` | 0.55 | Probability khi ray hit obstacle | Tăng = "tin" hit hơn |
| `miss_probability` | 0.49 | Probability khi ray xuyên qua free space | Giảm = "tin" miss hơn → nhanh clear false obstacles |

### 2.2 Global SLAM — pose_graph

#### Optimization Scheduling

| Parameter | Default | Mô tả | Tuning |
|-----------|---------|-------|--------|
| `optimize_every_n_nodes` | 90 | Chạy optimization mỗi N nodes | **Set 0 để TẮT global SLAM** khi debug local SLAM |

#### Constraint Builder — Loop Closure Detection

| Parameter | Default | Mô tả | Tuning |
|-----------|---------|-------|--------|
| `sampling_ratio` | 0.3 | Tỉ lệ subsampling nodes | Giảm → nhanh hơn nhưng miss loop closure |
| `max_constraint_distance` | 15. | Khoảng cách tối đa xét constraint (m) | Giảm → giới hạn search, nhanh hơn |
| `min_score` | 0.55 | Score tối thiểu chấp nhận constraint | **Tăng 0.6-0.65** nếu false loop closure |
| `global_localization_min_score` | 0.6 | Score tối thiểu global localization | Thường >= min_score |
| `log_matches` | true | Log histogram constraint matches | **Giữ bật khi debug**, tắt khi production |

#### FastCorrelativeScanMatcher (Loop Closure)

| Parameter | Default | Mô tả |
|-----------|---------|-------|
| `linear_search_window` | 7. | Search window tịnh tiến (m) |
| `angular_search_window` | 0.524 (~30°) | Search window xoay (rad) |
| `branch_and_bound_depth` | 7 | Depth search tree — ảnh hưởng resolution levels |

#### Optimization Problem

| Parameter | Default | Mô tả | Phenikaa-X |
|-----------|---------|-------|------------|
| `huber_scale` | 1e1 | Scale Huber loss (outlier handling) | Giảm nếu có false loop closure |
| `odometry_translation_weight` | 1e5 | Weight odometry translation | **Giảm 1e3-1e4** trên sàn epoxy |
| `odometry_rotation_weight` | 1e5 | Weight odometry rotation | **Giảm mạnh hoặc set 0** — wheel slip |
| `local_slam_pose_translation_weight` | 1e5 | Weight local SLAM pose translation | — |
| `local_slam_pose_rotation_weight` | 1e5 | Weight local SLAM pose rotation | — |
| `ceres_solver_options.max_num_iterations` | 50 | Max iterations global optimization | Tăng nếu cần accuracy |
| `ceres_solver_options.num_threads` | 7 | Threads global optimization | Set = số CPU cores |
| `log_solver_summary` | false | Log solver summary | **Bật khi debug** convergence |

### 2.3 Pure Localization — Config bổ sung

| Parameter | Default | Mô tả | Tuning |
|-----------|---------|-------|--------|
| `global_sampling_ratio` | 0.003 | Tỉ lệ global constraint search | Giảm cho pure localization nếu cần |
| `global_constraint_search_after_n_seconds` | 10. | Thời gian chờ giữa 2 lần global search | **Tăng** để giảm CPU |

> [!IMPORTANT]
> **`submaps.resolution` PHẢI KHỚP với resolution trong .pbstream.** Dùng resolution khác → không hoạt động.

> [!WARNING]
> **Pure Localization CPU có thể CAO HƠN SLAM mode** — hệ thống phải match scan mới với **toàn bộ frozen submaps** (map lớn → search scope lớn). Giảm bằng: `global_sampling_ratio` thấp, `global_constraint_search_after_n_seconds` cao.

---

## 3. Tuning Methodology

### 3.1 Nguyên tắc

1. **Tune MỘT parameter mỗi lần** — thay đổi nhiều cùng lúc → không biết cái nào gây thay đổi
2. **Weights chỉ có ý nghĩa tương đối** — double tất cả = không thay đổi gì
3. **Tune trên platform, không phải individual recording** — config phải work cho nhiều environment
4. **Normalize weights khi xong** — dễ hiểu tỉ lệ cho team

### 3.2 Quy trình 3 bước

```
Step 1: LOCAL SLAM (Frontend)
══════════════════════════════
Mục tiêu: submaps chất lượng, scan matching ổn định

a. TẮT global SLAM:
   optimize_every_n_nodes = 0
   → Isolate local SLAM để debug riêng

b. Kiểm tra submap size:
   submaps.num_range_data — "đủ nhỏ để drift < resolution,
   đủ lớn để distinct cho loop closure"
   Thường 90-120 cho 2D LiDAR 10Hz

c. Tune CeresScanMatcher weights:
   Bắt đầu từ defaults
   - Map "trôi"  → tăng occupied_space_weight
   - Map "cứng"  → giảm translation/rotation_weight

d. Xem xét RealTimeCorrelativeScanMatcher:
   Bật nếu: không có IMU, odometry rất kém, map méo cục bộ
   Tốn CPU nhưng robust hơn nhiều


Step 2: GLOBAL SLAM (Backend)
══════════════════════════════
Mục tiêu: loop closure đúng, không false positive

a. BẬT lại: optimize_every_n_nodes = 90

b. Kiểm tra loop closure:
   Bật constraint_builder.log_matches → xem histogram
   - min_score quá thấp → false loop closure → map "nhảy"
   - min_score quá cao → miss loop closure → drift không sửa

c. Tune sampling và search:
   sampling_ratio 0.3 là balance tốt
   Giảm nếu CPU bottleneck

d. Kiểm tra optimization convergence:
   Bật log_solver_summary
   Không converge → tăng max_num_iterations


Step 3: SENSOR FUSION (Pose Extrapolator)
══════════════════════════════════════════
Mục tiêu: initial guess tốt cho CeresScanMatcher

a. IMU calibration:
   imu_gravity_time_constant: tăng → ổn định, giảm → phản hồi nhanh

b. Odometry weights trong global optimization:
   odometry_translation_weight: giảm trên sàn epoxy
   odometry_rotation_weight: giảm MẠNH hoặc = 0
   (Official docs: "odometry from wheel encoders often has a high
    uncertainty in rotation. In this case, the rotation weight can
    be reduced, e.g. even to zero.")
```

### 3.3 Tuning cho Pure Localization

```
Pure Localization — checklist:
══════════════════════════════
1. Bật pure_localization_trimmer (hoặc pure_localization = true)

2. Giảm mạnh latency:
   - global_sampling_ratio: 0.001-0.01
   - constraint_builder.sampling_ratio: giảm tương ứng
   - global_constraint_search_after_n_seconds: tăng

3. CRITICAL: submaps.resolution PHẢI KHỚP .pbstream

4. CPU có thể cao hơn SLAM mode
   → Giảm global_sampling_ratio, tăng search interval
```

### 3.4 Low Latency Tuning — Thứ tự ưu tiên

Khi cần giảm latency, thử từng bước — từ ít ảnh hưởng accuracy đến nhiều:

**Global SLAM:**
1. Giảm `optimize_every_n_nodes`
2. Tăng `num_background_threads` = số CPU cores
3. Giảm `global_sampling_ratio`
4. Giảm `constraint_builder.sampling_ratio`
5. Tăng `constraint_builder.min_score`
6. Giảm adaptive voxel filter points/range
7. Tăng `voxel_filter_size`, `submaps.resolution`
8. Giảm search window sizes
9. Tăng `global_constraint_search_after_n_seconds`
10. Giảm `max_num_iterations`

**Local SLAM:**
1. Tăng `voxel_filter_size`
2. Tăng `submaps.resolution`
3. Giảm adaptive voxel filter points
4. Giảm `max_range`
5. Giảm `submaps.num_range_data`

> [!NOTE]
> Tăng voxel size → scan matching scores tăng → có thể cần điều chỉnh score thresholds tương ứng.

### 3.5 Phenikaa-X Epoxy Floor Recipe

Config recipe cho sàn sơn epoxy — wheel slip cao, encoder không tin cậy:

```
Sàn Epoxy — Config Recipe:
══════════════════════════

1. GIẢM trust odometry:
   ceres_scan_matcher.translation_weight:   10 → 1-5
   ceres_scan_matcher.rotation_weight:      40 → 5-10
   odometry_translation_weight:             1e5 → 1e3-1e4
   odometry_rotation_weight:                1e5 → 0 (hoặc 1e2)

2. TĂNG trust LiDAR:
   ceres_scan_matcher.occupied_space_weight: 1 → 10-20

3. IMU bù rotation:
   use_imu_data = true
   imu_gravity_time_constant: 10 (default, điều chỉnh nếu cần)

4. Pose Extrapolator (nếu dùng imu_based mode):
   imu_acceleration_weight:       tăng
   imu_rotation_weight:           tăng
   odometry_translation_weight:   giảm
   odometry_rotation_weight:      giảm mạnh

5. Xem xét bật correlative:
   use_online_correlative_scan_matching = true
   (nếu vẫn map méo sau bước 1-4)

6. Differential drive specifics:
   Robot xoay tại chỗ → wheel slip CAO NHẤT
   Có thể tăng motion_filter.max_angle_radians
   → bỏ qua scan khi đang xoay (data quality thấp)
```

---

## 4. C# Port Guide

### 4.1 Dependency Mapping

| C++ Component | Vai trò | C#/.NET Alternative | Độ khó |
|---------------|---------|---------------------|--------|
| **Ceres Solver** | Nonlinear least squares: scan matching + pose graph | Math.NET Numerics `LevenbergMarquardtMinimizer` | **Khó nhất** |
| **Eigen** | Linear algebra | `System.Numerics`, Math.NET `Matrix<double>` | Trung bình |
| **protobuf** | Serialization (.pbstream) | `Google.Protobuf` NuGet | Dễ |
| **absl** | Google utilities | .NET standard libraries | Dễ |
| **Lua** | Config parsing | JSON/YAML (Newtonsoft.Json, YamlDotNet) | Dễ — cần map parameter names |
| **ROS2 wrapper** | Sensor input, tf, map publishing | Custom message passing | **Team đã làm** |

### 4.2 Ceres Solver Replacement

Ceres dùng cho 2 bài toán khác nhau:

```
1. CeresScanMatcher (Local SLAM):
   - Tối ưu 3 biến (dx, dy, dθ)
   - Nhỏ, PHẢI real-time (< 100ms)
   - Math.NET LevenbergMarquardtMinimizer phù hợp

2. Pose Graph Optimization (Global SLAM):
   - Tối ưu N × 3 biến (N poses)
   - Lớn, chạy background
   - Math.NET có thể không đủ → cần benchmark
```

**Alternatives cho pose graph optimization:**
- **g2o** (.NET binding qua P/Invoke) — chuyên graph-based optimization, dùng trong SLAM Toolbox
- **Custom LM solver** — đơn giản nhất cho scan matching (chỉ 3 biến)
- **GTSAM** (Georgia Tech) — mạnh nhất, nhưng C++ only, cần binding

**Benchmark g2o vs Ceres** (Qiu et al., 2025 — scan matching):

| Metric | Ceres | g2o |
|--------|-------|-----|
| RMSE | **0.496** | 0.516 |
| Thời gian | **1.14 ms** | 1.59 ms |
| Iterations trung bình | **13** | 23 |

Ceres nhanh hơn 28%, ít iteration hơn 43%. Nhưng g2o có pluggable interface linh hoạt hơn.

### 4.3 Auto-differentiation — Thách thức lớn nhất

```
Ceres C++ dùng auto-differentiation:
  - Định nghĩa cost function bằng template
  - Compiler tự tính Jacobian (∂cost/∂T) chính xác
  - Không cần tính tay → không sai gradient

C# KHÔNG có equivalent trực tiếp. 3 options:

  Option 1: Analytic derivatives (tính Jacobian bằng tay)
    ✓ Nhanh nhất
    ✗ Dễ sai → scan matching sai → map méo
    ✗ Phải tính lại khi thay đổi cost function

  Option 2: Numerical differentiation (finite differences)
    ✓ Đơn giản implement
    ✗ Chậm hơn (evaluate cost function nhiều lần)
    ✗ Precision thấp hơn (truncation error)

  Option 3: Dual numbers / forward-mode AD library
    ✓ Chính xác như auto-diff
    ✗ Cần tìm/viết library cho C# (ví dụ: AutoDiff.NET)
```

**Recommendation:**
- **CeresScanMatcher** (3 biến): Option 1 (analytic) — đủ đơn giản để tính tay, verify bằng Option 2
- **Pose Graph** (N×3 biến): Option 2 (numerical) hoặc Option 3 nếu có library

### 4.4 Threading Model

```
Cartographer C++:
  Frontend: 1 dedicated thread, real-time (< 100ms/scan)
  Backend:  1+ background threads
  Communication: mutex + condition variable

C#/.NET:
  Frontend: Dedicated thread hoặc Task với priority
  Backend:  Task.Run() hoặc dedicated threads
  Communication: ConcurrentQueue, lock, SemaphoreSlim
```

> [!WARNING]
> **GC Pause là risk lớn nhất.** .NET GC (Gen 2 collection) có thể pause 10-50ms. Nếu xảy ra trong scan matching → vượt 100ms deadline.
>
> Mitigation:
> - Object pooling (`ArrayPool`, `ObjectPool`) → giảm allocation
> - `GC.TryStartNoGCRegion()` cho critical path
> - .NET 10: Dynamic PGO + improved GC → pause ngắn hơn
> - Monitor GC pause via EventCounters

### 4.5 Floating Point

```
C++ double vs C# double:
  - Cả hai IEEE 754 64-bit → GIỐNG NHAU về precision
  - Khác biệt nhỏ có thể xảy ra:
    * FMA: C++ compiler có thể tự dùng, C# không
    * Intermediate precision: C++ x87 FPU 80-bit, C# consistent 64-bit
    * Math functions: sin/cos/exp implementation khác ở last bits
  - Impact: convergence hơi khác, kết quả cuối tương đương
  - Validate: so sánh C++ vs C# cùng input → acceptable nếu < 1e-6 difference
```

---

## 5. SLAM Toolbox Comparison

### 5.1 Architecture

```
SLAM Toolbox Pipeline:

  LiDAR scan
      │
      ▼
  Karto Scan Matcher
  (modified Open Karto — SRI International)
      │
      ▼
  Graph Construction
  (nodes = poses, edges = scan match constraints)
      │
      ▼
  Graph Optimizer (PLUGGABLE):
  ├── CeresSolver (default)
  ├── SpaSolver (Sparse Pose Adjustment)
  └── G2oSolver
      │
      ▼
  Map Generation (occupancy grid)
```

Điểm khác biệt lớn: **pluggable optimizer** — Cartographer hardcode Ceres, SLAM Toolbox cho phép swap optimizer runtime.

### 5.2 Operating Modes

| Mode | Mô tả | Tương đương Cartographer |
|------|-------|------------------------|
| Synchronous | Xử lý scan theo thứ tự, chờ optimization | — |
| **Asynchronous** | Không chờ, real-time mapping (phổ biến nhất) | SLAM mode |
| Localization | Load map, chỉ localize | Pure Localization mode |
| **Lifelong** | Cập nhật map liên tục qua nhiều sessions | **Không có** trong Cartographer |
| Map Merging | Ghép nhiều map thành 1 | **Không có** trong Cartographer |

### 5.3 Benchmark

**MDPI Electronics, 2024** — "From Simulation to Reality":

| Metric | SLAM Toolbox | Cartographer | Ghi chú |
|--------|-------------|-------------|---------|
| ATE (Absolute Trajectory Error) | **0.13 m** | 0.21 m | SLAM Toolbox chính xác hơn ~38% |
| CPU Usage | ~70% | ~138% | Cartographer tốn ~2x (correlative search) |
| RAM | ~293 MB | ~157 MB | Cartographer efficient hơn về memory |
| Dynamic objects | **Tốt hơn** | Tốt cho static | SLAM Toolbox handle movement tốt hơn |

**PMC, 2022** — 2D SLAM algorithms:

| Metric | Cartographer | GMapping |
|--------|-------------|---------|
| Mean Error | **5.5 cm** | 15 cm |
| CPU | 138% | 52% |
| Memory | 157 MB | 194 MB |

> [!NOTE]
> Benchmarks trên ROS2 native. C# port sẽ có performance profile khác.

### 5.4 Feature Comparison

| Feature | Cartographer | SLAM Toolbox |
|---------|-------------|-------------|
| Scan Matching | CeresScanMatcher + Correlative | Karto (correlation-based) |
| Backend | Pose graph + Ceres | Graph + pluggable solver |
| Loop Closure | FastCorrelative + Ceres refinement | Scan matching based |
| 3D Support | **Có** (2D + 3D) | Không (chỉ 2D) |
| Lifelong Mapping | Không | **Có** |
| Map Merging | Không | **Có** |
| ROS2 Integration | Limited (unmaintained) | **Native** (Steve Macenski = Nav2 maintainer) |
| Maintained | **Không** (Google abandoned) | **Có** (actively maintained) |
| Difficulty | Cao (nhiều parameters) | Trung bình |

### 5.5 Khi nào chọn gì

```
ĐÃ INVEST C# port (Phenikaa-X):
  → Cartographer — algorithm sound, team đã port
  → KHÔNG cần switch sang SLAM Toolbox
  → Focus: hiểu sâu để tune/debug C# port

NẾU BẮT ĐẦU project mới:
  → SLAM Toolbox là default choice:
    * Actively maintained
    * Nav2 native integration
    * Lifelong mapping
    * Pluggable optimizer
  → Cartographer chỉ nếu cần 3D SLAM hoặc proven accuracy cao nhất

So sánh algorithm — cả hai graph-based:
  Cartographer:   submap-centric → scale tốt cho map CỰC LỚN
  SLAM Toolbox:   scan-centric → linh hoạt hơn (lifelong, incremental)
```

---

## 6. Troubleshooting

### 6.1 Common Issues

| Issue | Triệu chứng | Nguyên nhân | Giải pháp |
|-------|------------|-------------|----------|
| Map distortion | Tường cong, phòng méo | Scan matching local minimum | Bật correlative, tăng `occupied_space_weight` |
| Loop closure sai | Map "nhảy" đột ngột | `min_score` quá thấp | Tăng `min_score` (0.6-0.65), giảm `huber_scale` |
| Không loop closure | Drift tích lũy, map không khép kín | `min_score` quá cao | Giảm `min_score`, tăng `sampling_ratio` |
| CPU quá cao | Lag, scan backlog | Correlative + global optimization | Giảm `sampling_ratio`, tăng `optimize_every_n_nodes` |
| Pure Loc CPU | CPU cao hơn SLAM mode | Match vs toàn bộ frozen submaps | Giảm `global_sampling_ratio`, tăng search interval |
| Submap overlap kém | Loop closure không phát hiện | `num_range_data` quá lớn | Giảm `num_range_data` |
| Robot mất vị trí | Pose nhảy lung tung | Initial guess quá xa | Bật correlative, tăng search window, kiểm tra IMU |
| Map không cập nhật (Pure Loc) | Vật mới không hiện | Đúng behavior | Pure Localization chỉ dùng frozen map — cần remap nếu môi trường thay đổi |

### 6.2 Debugging Workflow

```
Debug Cartographer — 5 bước:
════════════════════════════

1. ISOLATE — Tắt Global SLAM:
   optimize_every_n_nodes = 0
   → Local SLAM hoạt động tốt chưa?

2. BẬT LOGGING:
   constraint_builder.log_matches = true
   optimization_problem.log_solver_summary = true

3. CHECK METRICS:
   - Scan matching latency:  phải < 100ms
   - Constraint scores:      histogram peak > min_score?
   - Optimization residuals: giảm qua iterations?

4. SO SÁNH trước/sau:
   - Serialize state → evaluation
   - Hoặc visual so sánh submaps

5. KIỂM TRA SENSOR DATA:
   - IMU: gravity vector đúng hướng?
   - Encoder: forward = positive?
   - LiDAR: min/max range hợp lý?
   - Timestamps: monotonic, không gap lớn?
```

### 6.3 Differential Drive trên sàn epoxy

```
Đặc thù Phenikaa-X:
════════════════════

Wheel slip cao nhất khi:
  - Robot xoay tại chỗ (2 bánh ngược chiều)
  - Tăng/giảm tốc đột ngột
  - Đi trên vùng sàn ướt/dầu

Hệ quả:
  - Encoder overestimate rotation → drift theta nhanh
  - Encoder overestimate translation khi slip
  - Initial guess sai → Ceres cần "sửa" nhiều → risk vượt 100ms

Mitigation chain:
  1. Pose Extrapolator: giảm odometry weights, tăng IMU weights
  2. CeresScanMatcher: giảm translation/rotation_weight, tăng occupied_space_weight
  3. Global optimization: giảm/zero odometry_rotation_weight
  4. Fallback: bật RealTimeCorrelativeScanMatcher
```

---

## 7. Glossary — Parameters

Mục đích: tra cứu nhanh parameter → hiểu ý nghĩa bằng ngôn ngữ đơn giản.

### Local SLAM

| Parameter | Ý nghĩa đơn giản |
|-----------|------------------|
| `occupied_space_weight` | "Tin LiDAR bao nhiêu" — tăng = tin scan hơn |
| `translation_weight` | "Tin odometry translation bao nhiêu" — giảm = cho scan matcher sửa nhiều |
| `rotation_weight` | "Tin odometry rotation bao nhiêu" — giảm trên sàn trơn |
| `num_range_data` | "Bao nhiêu scan = 1 submap" — cân bằng drift vs graph size |
| `voxel_filter_size` | "Lọc scan thô cỡ nào" — tăng = nhanh hơn, kém chính xác |
| `use_online_correlative_scan_matching` | "Brute-force search trước Ceres?" — bật = robust, tốn CPU |
| `use_imu_data` | "Dùng IMU không?" — true trên sàn epoxy |

### Global SLAM

| Parameter | Ý nghĩa đơn giản |
|-----------|------------------|
| `optimize_every_n_nodes` | "Chạy optimization mỗi bao nhiêu poses" — 0 = tắt global SLAM |
| `min_score` | "Loop closure phải khớp bao nhiêu mới tin" — cao = ít false positive, risk miss |
| `sampling_ratio` | "Tỉ lệ nodes kiểm tra loop closure" — giảm = nhanh, miss nhiều hơn |
| `huber_scale` | "Giảm ảnh hưởng constraint lạ" — giảm = aggressive loại outlier |
| `odometry_rotation_weight` | "Tin encoder rotation bao nhiêu trong optimization" — 0 trên sàn trơn |

### Pure Localization

| Parameter | Ý nghĩa đơn giản |
|-----------|------------------|
| `global_sampling_ratio` | "Tần suất tìm match với frozen map" — giảm = bớt CPU |
| `global_constraint_search_after_n_seconds` | "Chờ bao lâu giữa 2 lần global search" — tăng = bớt CPU |

---

## Sources

- [Cartographer Algorithm Walkthrough](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html)
- [Cartographer Tuning Methodology](https://google-cartographer-ros.readthedocs.io/en/latest/tuning.html)
- [Cartographer Configuration Docs](https://google-cartographer.readthedocs.io/en/latest/configuration.html)
- [trajectory_builder_2d.lua — GitHub](https://github.com/cartographer-project/cartographer/blob/master/configuration_files/trajectory_builder_2d.lua)
- [pose_graph.lua — GitHub](https://github.com/cartographer-project/cartographer/blob/master/configuration_files/pose_graph.lua)
- [g2o vs Ceres in Cartographer SLAM (Qiu et al., 2025)](https://arxiv.org/abs/2507.07142)
- [From Simulation to Reality: SLAM Toolbox vs Cartographer (MDPI Electronics, 2024)](https://www.mdpi.com/2079-9292/14/24/4822)
- [2D SLAM Algorithms Comparison (PMC, 2022)](https://pmc.ncbi.nlm.nih.gov/articles/PMC9506160/)
- [SLAM Toolbox — GitHub](https://github.com/SteveMacenski/slam_toolbox)
- [Math.NET Numerics — LevenbergMarquardtMinimizer](https://numerics.mathdotnet.com/api/MathNet.Numerics.Optimization/LevenbergMarquardtMinimizer.htm)

---

> **Đọc tiếp:** Layer 4 — [SLAM Runtime Pipeline](slam-runtime-pipeline.md) (sensor sync, 10-step pipeline, threading, pure localization runtime) | Layer 5 — [Ceres Optimization](ceres-optimization.md) (cost function deep-dive, C# AD strategy)
> **Quay lại:** [Layer 2 — SLAM Building Blocks](slam-building-blocks.md) | [Layer 1 — Localization Fundamentals](fundamentals.md)
