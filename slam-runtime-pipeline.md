# SLAM Runtime Pipeline: Cartographer Internals

> **Đối tượng:** Team Software (debug/maintain C# port) và Team vận hành (hiểu hệ thống runtime).
> **Mục tiêu:** Hiểu **hệ thống Cartographer chạy thế nào** ở runtime — từ sensor data đến pose output. Layer 2-3 giải thích thuật toán; layer này giải thích **data flow, timing, threading, và system behavior**.
> **Prerequisite:** Đã đọc [Layer 3 — SLAM Implementation](slam-implementation.md).
> **Đọc trong:** 35-45 phút.
> **Phiên bản:** 2026-03-17 | **Phenikaa-X context:** Cartographer C#/.NET, differential drive, 2D LiDAR + IMU + Encoders, sàn epoxy.

---

## Table of Contents

1. [Sensor Synchronization — OrderedMultiQueue](#1-sensor-synchronization--orderedmultiqueue)
2. [Local SLAM Pipeline Step-by-Step](#2-local-slam-pipeline-step-by-step)
3. [Submap Lifecycle](#3-submap-lifecycle)
4. [Pose Extrapolator Chi Tiết](#4-pose-extrapolator-chi-tiết)
5. [Threading Model](#5-threading-model)
6. [Pure Localization Runtime](#6-pure-localization-runtime)
7. [Parameter Dependency Map](#7-parameter-dependency-map)
8. [Từ Signals đến Resilience](#8-từ-signals-đến-resilience)

---

## 1. Sensor Synchronization — OrderedMultiQueue

### Bài toán

AMR Phenikaa-X có 3 sensor chạy ở tần suất khác nhau:

| Sensor | Tần suất | Data type |
|--------|----------|-----------|
| 2D LiDAR | 10-15 Hz | Range data (mảng khoảng cách) |
| IMU | 100-200 Hz | Linear acceleration + Angular velocity |
| Wheel Encoders | 50 Hz | Odometry pose (x, y, θ) |

**Vấn đề**: Sensor data đến **bất đồng bộ** — IMU data xen giữa 2 LiDAR scan, odometry có thể đến trễ. Cartographer cần xử lý **theo đúng thứ tự thời gian**, bất kể thứ tự nhận được.

### Cơ chế Collator + OrderedMultiQueue

Cartographer giải quyết bằng hệ thống hàng đợi có thứ tự:

```
Sensor Collation Flow:

LiDAR (10Hz)  ──→ Queue[trajectory_0, lidar]  ──┐
IMU (100Hz)   ──→ Queue[trajectory_0, imu]    ──┼──→ OrderedMultiQueue
Odom (50Hz)   ──→ Queue[trajectory_0, odom]   ──┘         │
                                                           ▼
                                                   Dispatch theo timestamp
                                                   tăng dần (chronological)
                                                           │
                                                           ▼
                                                 last_dispatched_time
                                                  (enforce ordering)
                                                           │
                                                           ▼
                                                LocalTrajectoryBuilder
```

**Luồng hoạt động:**

1. Mỗi sensor có **queue riêng**, key = `(trajectory_id, sensor_id)`
2. OrderedMultiQueue kiểm tra tất cả queue, tìm data có **timestamp nhỏ nhất**
3. Dispatch data đó cho LocalTrajectoryBuilder xử lý
4. Cập nhật `last_dispatched_time` — mọi data sau này phải có timestamp > giá trị này
5. Nếu data đến với timestamp ≤ `last_dispatched_time` → **assertion failure** (crash trong C++, exception trong C#)

### Vấn đề thực tế: Clock Synchronization

| Tình huống | Hệ quả | Giải pháp |
|------------|--------|-----------|
| LiDAR và IMU có clock lệch vài trăm ms | Queue IMU đầy trong khi LiDAR chờ → latency khởi động | Đồng bộ clock trước khi bắt đầu SLAM |
| Sensor restart giữa chừng → timestamp nhảy về 0 | Assertion failure → crash | Detect và handle timestamp reset |
| Network delay không đều (nếu sensor qua Ethernet) | Data đến không theo thứ tự → queue chờ lâu | Buffer + sort trước khi đưa vào Collator |

> [!NOTE]
> **Phenikaa-X**: Khi port sang C#, không dùng ROS nên phải **tự implement** cơ chế timestamp synchronization. Nếu LiDAR và IMU dùng clock riêng (không có hardware sync), cần calibrate offset ban đầu. Assertion failure trong C++ = crash process; trong C# nên throw exception có log chi tiết thay vì crash.

### Dispatch Order — Ví dụ cụ thể

```
Timeline (ms):    0    10   20   30   40   50   60   70   80   90   100
LiDAR:            L1                                                 L2
IMU:              I1   I2   I3   I4   I5   I6   I7   I8   I9   I10
Odom:             O1        O2        O3        O4        O5

Dispatch order: I1, L1, O1, I2, O2, I3, I4, O3, I5, I6, O4, I7, I8, O5, I9, I10, L2
                (sorted by timestamp, regardless of arrival order)
```

Giữa 2 LiDAR scan (100ms), Cartographer nhận ~10 IMU readings và ~5 odometry readings. Tất cả được xử lý theo thứ tự timestamp trước khi LiDAR scan tiếp theo kích hoạt scan matching.

---

## 2. Local SLAM Pipeline Step-by-Step

Khi range data (LiDAR scan) được dispatch từ OrderedMultiQueue, Cartographer chạy pipeline 10 bước. **Toàn bộ phải hoàn thành trước khi scan tiếp theo đến** (< 100ms ở 10Hz LiDAR).

```
Raw LiDAR Scan
    │
    ▼
[1] ── Bandpass Filter ──────────── Loại điểm quá gần/xa
    │
    ▼
[2] ── Fixed Voxel Filter ──────── Giảm mật độ điểm đều
    │
    ▼
[3] ── Adaptive Voxel Filter ───── Đảm bảo target số điểm
    │
    ▼
[4] ── Pose Extrapolator ───────── Initial guess từ IMU + Odom
    │
    ▼
[5] ── (Optional) RealTimeCorrelativeScanMatcher ── Refined guess
    │
    ▼
[6] ── CeresScanMatcher ────────── Optimized pose (scan vs submap)
    │
    ▼
[7] ── Motion Filter ───────────── Bỏ scan nếu robot đứng yên
    │
    ▼
[8] ── Insert vào Submap ───────── Cập nhật probability grid
    │
    ▼
[9] ── Submap Freeze Check ─────── Đóng băng nếu đủ scan
    │
    ▼
[10] ─ Gửi Node cho Global SLAM ── Background processing
```

### Bước 1: Bandpass Filter

```
Config: min_range, max_range

Raw scan: [0.02, 0.5, 3.2, 8.1, 24.5, 25.1, inf]
                │     │    │    │     │     │    │
After:    [skip, 0.5, 3.2, 8.1, 24.5, skip, skip]
           <min                        >max  inf
```

- Loại điểm gần hơn `min_range` (thường 0.1m) — thường là robot "thấy" chính nó
- Loại điểm xa hơn `max_range` — nhiễu, không đáng tin
- **Điểm mất (miss)**: Tia LiDAR không trúng vật trong `missing_data_ray_length` → vẫn hữu ích để đánh dấu **free space** trong submap

### Bước 2-3: Voxel Filters — Hai tầng lọc

**Fixed Voxel Filter** (Bước 2):
- Chia không gian thành voxels (ô vuông) kích thước cố định
- Giữ 1 điểm/voxel (centroid hoặc random)
- Giảm density đều — scan 1000 điểm → có thể còn 300-400

**Adaptive Voxel Filter** (Bước 3):
- Mục tiêu: đạt `min_num_points` (ví dụ 200) hoặc `max_length` voxel size
- Nếu sau fixed filter còn quá nhiều → tăng voxel size cho đến khi đạt target
- Nếu quá ít → giữ nguyên (không thể thêm điểm)

```
Ví dụ:
Raw scan:          1000 điểm
After fixed (5cm): 400 điểm   ← density đều
After adaptive:    200 điểm   ← đủ cho scan matching, không quá nặng
```

> [!NOTE]
> **Phenikaa-X tuning**: `voxel_filter_size` quá lớn → mất chi tiết → scan matching kém. Quá nhỏ → nhiều điểm → chậm. Với 2D LiDAR 200-270° FoV, 0.025-0.05m thường phù hợp. Adaptive filter đảm bảo số điểm nhất quán bất kể mật độ scan gốc.

### Bước 4: Pose Extrapolator — Initial Guess

Pose Extrapolator sử dụng IMU + Odometry data (đã tích lũy giữa 2 LiDAR scan) để **dự đoán robot đang ở đâu**. Đây là initial guess cho scan matching.

Chi tiết implementation → [Section 4: Pose Extrapolator Chi Tiết](#4-pose-extrapolator-chi-tiết).

**Tại sao quan trọng**: CeresScanMatcher (Bước 6) là **local optimizer** — chỉ tìm minimum gần initial guess. Nếu initial guess sai > 1 voxel → Ceres có thể converge vào **local minimum sai**.

### Bước 5: (Optional) RealTimeCorrelativeScanMatcher

- Khi `use_online_correlative_scan_matching = true`
- Brute-force search trong window nhỏ quanh initial guess
- Tìm global best match trong search window → refined guess cho Ceres
- **Khi nào bật**: odometry kém, initial guess không tin cậy (sàn epoxy!)
- **Trade-off**: chậm hơn (thêm 5-20ms), nhưng robust hơn

```
Không có correlative:
  Extrapolator guess (có thể sai) ──→ Ceres (local) ──→ có thể sai

Có correlative:
  Extrapolator guess ──→ Correlative (global trong window) ──→ Ceres (local) ──→ chính xác hơn
```

> [!NOTE]
> **Phenikaa-X**: Trên sàn epoxy, wheel slip làm odometry drift nhanh → initial guess từ Pose Extrapolator có thể sai đáng kể. **Khuyến nghị bật** `use_online_correlative_scan_matching` — chấp nhận thêm latency để tăng robustness. Nếu total pipeline vẫn < 100ms thì không có vấn đề.

### Bước 6: CeresScanMatcher

Tối ưu pose (Δx, Δy, Δθ) bằng Levenberg-Marquardt, minimize:

```
Cost = w_occupied × Σ(1 - M_smooth(T(ξ) × hᵢ))²    ← scan khớp map
     + w_translation × ‖Δt‖²                          ← không xa initial guess
     + w_rotation × Δθ²                                ← không xoay nhiều
```

Chi tiết toán học → [Layer 5 — Ceres Optimization](ceres-optimization.md).

**Output**: Optimized pose — vị trí robot tốt nhất khớp với submap hiện tại.

### Bước 7: Motion Filter

```
Config: max_time_seconds, max_distance_meters, max_angle_radians

If (time_since_last_insert < max_time AND
    distance_moved < max_distance AND
    angle_rotated < max_angle):
    → SKIP — không insert scan này vào submap
    → Giảm tải, tránh scan trùng lặp khi robot đứng yên
```

- Robot đứng yên tại docking station → motion filter bỏ hàng trăm scan/phút
- Giảm số nodes trong pose graph → Global SLAM nhẹ hơn
- **Rủi ro nếu threshold quá lớn**: bỏ scan khi robot đang di chuyển → submap thiếu coverage

### Bước 8-9: Submap Insert & Freeze Check

Scan được insert vào **submap hiện tại** (chi tiết → [Section 3](#3-submap-lifecycle)).

Nếu submap đã nhận đủ `num_range_data` scan → **freeze** (đóng băng):
- Submap trở thành read-only
- Tạo submap mới (active)
- Submap frozen trở thành reference cho Global SLAM constraint search

### Bước 10: Gửi Node cho Global SLAM

Mỗi scan insert thành công tạo ra 1 **node** trong pose graph:
- Node chứa: pose, scan data (filtered), timestamp
- Node + submap info được đưa vào **work queue** cho Global SLAM thread
- Global SLAM chạy background — không block Local SLAM

### Timing Budget

```
Ví dụ budget cho LiDAR 10Hz (100ms/scan):

Bước 1-3 (Filters):       5-10 ms
Bước 4 (Extrapolator):    < 1 ms
Bước 5 (Correlative):     0 hoặc 5-20 ms (nếu bật)
Bước 6 (CeresScanMatch):  10-30 ms (20 iterations max)
Bước 7 (Motion Filter):   < 1 ms
Bước 8-9 (Submap):        5-10 ms
Bước 10 (Queue):          < 1 ms
──────────────────────────────────────
Total:                     25-70 ms (phải < 100ms)
```

> [!IMPORTANT]
> **Phenikaa-X C# port**: .NET GC pause có thể thêm 10-50ms bất kỳ lúc nào. Nếu GC pause xảy ra giữa pipeline → vượt 100ms deadline → scan tiếp theo phải chờ → latency tích lũy. Xem [Section 5: Threading Model](#5-threading-model) để hiểu mitigation.

---

## 3. Submap Lifecycle

### 3.1 Submap Construction

Mỗi submap là một **probability grid** — lưới ô vuông (thường 5cm/cell) nơi mỗi cell chứa **odds** vị trí đó occupied hay free.

Khi scan match thành công và scan được insert:

```
Scan Insert vào Submap:

Robot ──────── tia LiDAR ──────────── Hit point (vật cản)
  ○ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ●
  │                                     │
  ▼                                     ▼
Cells tia đi qua = MISS (free)    Cell trúng = HIT (occupied)
→ Tăng probability free            → Tăng probability occupied
```

- **Hits**: Điểm LiDAR trúng vật → cell tại đó tăng probability occupied
- **Misses**: Tia từ robot đến hit point đi qua cells → các cell đó tăng probability free
- Nhiều scan chồng lên → probability **converge** → map chính xác hơn
- Cập nhật dùng **log-odds** (tránh floating-point underflow ở probability gần 0 hoặc 1)

### 3.2 Submap Freeze Mechanism

```
Submap Lifecycle:

[ACTIVE — đang nhận scan]
    │
    │ nhận đủ num_range_data scans (default ~90)
    ▼
[FINISHED / FROZEN]
    │
    ├── Không nhận scan mới nữa (read-only)
    ├── Trở thành reference cho Global SLAM constraint search
    └── Grid probability không thay đổi
```

**Tại sao freeze?**
- Trong phạm vi 1 submap, drift thấp (vì scan matching liên tục)
- Submap đủ nhỏ → drift bên trong < grid resolution (5cm)
- Sau khi freeze: submap trở thành "ground truth cục bộ" — Global SLAM điều chỉnh **quan hệ giữa submaps**, không sửa bên trong submap

**`num_range_data`** quyết định khi nào freeze:
- Giá trị nhỏ (60) → submap nhỏ, freeze nhanh → nhiều submaps → Global SLAM nặng hơn
- Giá trị lớn (150) → submap lớn, drift tích lũy bên trong → loop closure kém chính xác

### 3.3 Two-Submap Overlap

Tại **mọi thời điểm**, Cartographer duy trì **2 submap active**:

```
Timeline:
         Submap N-1          Submap N           Submap N+1
    ┌──────────────────┐┌──────────────────┐
    │ ████████████████ ││ ██████████░░░░░░ │
    │   đang đầy       ││   mới tạo        │
    └──────────────────┘└──────────────────┘
                        ↑
                  overlap zone
                  (scan insert vào CẢ HAI)
```

- Khi submap cũ gần đầy → tạo submap mới
- Scan mới insert vào **cả 2 submap** (cũ + mới) trong giai đoạn overlap
- Đảm bảo không mất coverage tại ranh giới
- Khi submap cũ đầy → freeze → chỉ còn submap mới active

### 3.4 Pure Localization Trimmer — Sliding Window

Trong **pure localization mode** (load map có sẵn, chỉ localize):

```
Pure Localization — Submap Management:

Frozen Map (từ .pbstream):
    [S1] [S2] [S3] ... [S50]     ← read-only, không thay đổi
          ↕ constraints
Live Submaps (sliding window):
    [Sn-2] [Sn-1] [Sn]           ← max 3 (max_submaps_to_keep)
                    ↑
              submap mới nhất

Khi Sn+1 được tạo và Sn freeze:
    → Trim Sn-2 (xóa nodes + constraints liên quan)
    → Live submaps: [Sn-1] [Sn] [Sn+1]
```

**PureLocalizationTrimmer** giữ tối đa `max_submaps_to_keep` (thường 3):
- Khi submap mới freeze → submap cũ nhất bị **trim** (xóa nodes + constraints liên quan)
- Frozen trajectory (map gốc) **không bị trim** — luôn giữ nguyên
- Memory bounded: frozen map + sliding window → không tăng vô hạn

> [!NOTE]
> **Phenikaa-X**: Pure localization mode là chế độ vận hành chính (mapping chỉ chạy 1 lần). `max_submaps_to_keep = 3` là reasonable — đủ để duy trì overlap và constraint search, không tốn memory. Nếu robot chạy 24/7, memory sẽ ổn định (không như SLAM mode tăng liên tục).

---

## 4. Pose Extrapolator Chi Tiết

Pose Extrapolator là module **dự đoán pose giữa 2 LiDAR scan**. Đây là nguồn initial guess cho scan matching — chất lượng initial guess quyết định scan matching có converge đúng không.

### 4.1 Ba Data Streams

PoseExtrapolator duy trì 3 nguồn data song song:

| Stream | Nguồn | Tần suất | Vai trò |
|--------|-------|----------|---------|
| IMU data | Accelerometer + Gyroscope | 100-200 Hz | Rotation estimate (chính), Gravity direction |
| Odometry poses | Wheel encoders | 50 Hz | Translation estimate (chính) |
| SLAM poses | Kết quả scan matching | 10-15 Hz | Ground truth — calibrate velocity estimates |

### 4.2 ExtrapolatePose Logic

Khi cần pose tại thời điểm `t` (giữa 2 scan):

```
ExtrapolatePose(time t):

1. Lấy newest_pose ← pose cuối cùng từ scan matching (tại time t_last)

2. Tính translation (Δt → t):
   ├── Nếu CÓ odometry → dùng odometry delta:
   │     Δ_translation = odom(t) - odom(t_last)
   │     (Tính qua linear_velocity_from_odometry × Δtime)
   │
   └── Nếu KHÔNG có odometry → dùng SLAM velocity:
         Δ_translation = linear_velocity_from_poses × (t - t_last)

3. Tính rotation (Δt → t):
   ├── Nếu CÓ IMU → dùng ImuTracker:
   │     Tích phân angular_velocity từ t_last đến t
   │     (Chính xác nhất — 100-200 Hz)
   │
   ├── Nếu KHÔNG có IMU, CÓ odometry → dùng odometry rotation:
   │     Δ_rotation = angular_velocity_from_odometry × (t - t_last)
   │
   └── Nếu KHÔNG có cả hai → dùng SLAM rotation:
         Δ_rotation = angular_velocity_from_poses × (t - t_last)

4. Return: newest_pose ⊕ (Δ_translation, Δ_rotation)
```

### 4.3 Fallback Hierarchy

```
Rotation priority:                    Translation priority:
┌──────────────────────────┐         ┌──────────────────────────┐
│ 1. IMU angular velocity  │ ← best │ 1. Odometry delta        │ ← best
│    (100-200 Hz, chính xác│         │    (trực tiếp từ encoder)│
│     cho rotation)        │         │                          │
├──────────────────────────┤         ├──────────────────────────┤
│ 2. Odometry rotation     │         │ 2. SLAM pose velocity    │
│    (50 Hz, ít chính xác) │         │    (10 Hz, smoothed)     │
├──────────────────────────┤         └──────────────────────────┘
│ 3. SLAM pose rotation    │
│    (10 Hz, coarsest)     │
└──────────────────────────┘
```

> [!NOTE]
> **Phenikaa-X sàn epoxy**: Odometry translation bị drift (wheel slip) nhưng **vẫn tốt hơn không có gì** cho short-term extrapolation (100ms giữa 2 scan). IMU rotation thường vẫn chính xác vì slip chỉ ảnh hưởng translation, không ảnh hưởng angular velocity. → Fallback hierarchy mặc định hoạt động tốt: IMU cho rotation, odometry cho translation.

### 4.4 IMU Tracker và Gravity

**ImuTracker** xử lý IMU data liên tục:

1. **Tích phân angular velocity** → rotation estimate
   - `angular_velocity × Δt` cho mỗi IMU reading
   - Tích lũy qua quaternion multiplication

2. **Ước lượng gravity direction**:
   - Dùng **exponential moving average** của linear acceleration
   - `imu_gravity_time_constant` kiểm soát smoothing window
   - Khi robot đứng yên: acceleration ≈ gravity → ước lượng chính xác
   - Khi robot tăng tốc: acceleration = gravity + motion → cần smoothing mạnh

```
Gravity Estimation:

gravity_new = α × acceleration_measured + (1-α) × gravity_old

Với α = Δt / (imu_gravity_time_constant + Δt)

imu_gravity_time_constant LỚN (10s):
  → α nhỏ → lọc noise tốt, phản ứng chậm
  → Phù hợp: robot di chuyển liên tục, acceleration hay thay đổi

imu_gravity_time_constant NHỎ (1s):
  → α lớn → nhạy, nhưng noisy
  → Phù hợp: robot thường đứng yên
```

**Với 2D planar (Phenikaa-X)**: Gravity direction ít quan trọng (chỉ cần biết hướng "xuống" để project IMU data lên mặt phẳng). Nhưng nếu robot chạy trên dốc hoặc sàn không phẳng → gravity estimation ảnh hưởng roll/pitch correction.

### 4.5 Velocity Estimation

PoseExtrapolator duy trì 2 velocity estimates, cập nhật liên tục:

**`linear_velocity_from_odometry`**: Tính từ 2 odometry poses liên tiếp
```
v = (odom_pose_new.translation - odom_pose_old.translation) / Δt
```

**`linear_velocity_from_poses`**: Tính từ 2 SLAM poses liên tiếp (sau scan matching)
```
v = (slam_pose_new.translation - slam_pose_old.translation) / Δt
```

Odometry velocity được ưu tiên vì cập nhật thường xuyên hơn (50Hz vs 10Hz) → extrapolation mượt hơn.

---

## 5. Threading Model

### 5.1 Two-Thread Architecture

Cartographer chạy 2 nhóm thread với vai trò tách biệt:

```
┌─────────────────────────────────────────────────┐
│  FOREGROUND — Local SLAM Thread                  │
│                                                  │
│  Sensor data ──→ Filter ──→ Scan matching        │
│                  ──→ Submap insert ──→ Node       │
│                                          │       │
│  ⚡ Real-time critical (< 100ms/scan)    │       │
│  ⚡ Ảnh hưởng trực tiếp đến latency      │       │
└──────────────────────────────────────────│───────┘
                                           │ thread-safe queue
                                           ▼
┌─────────────────────────────────────────────────┐
│  BACKGROUND — Global SLAM Thread Pool            │
│                                                  │
│  Constraint search (FastCorrelativeScanMatcher)  │
│  Pose graph optimization (Ceres)                 │
│  Loop closure detection + correction             │
│                                                  │
│  ⏳ Không real-time — chạy khi có CPU            │
│  ⏳ Nếu chậm → drift tích lũy (nhưng không lag) │
└──────────────────────────────────────────────────┘
```

### 5.2 Giao tiếp giữa 2 Thread

- Local SLAM **produce**: nodes (pose + scan data) + submap info
- Global SLAM **consume**: lấy nodes từ queue, chạy constraint search
- Giao tiếp qua **thread-safe queue** — Local SLAM không bao giờ chờ Global SLAM
- `optimize_every_n_nodes` kiểm soát tần suất Global SLAM chạy optimization:
  - Giá trị lớn (90) → ít optimize → nhẹ CPU, drift sửa chậm
  - Giá trị nhỏ (10) → optimize thường → CPU nặng, drift sửa nhanh
  - Giá trị 0 → **tắt Global SLAM** (chỉ Local SLAM)

### 5.3 Khi Global SLAM Không Kịp

```
Scenario: Warehouse lớn, nhiều submaps

Local SLAM (10 nodes/s) ──→ Queue ──→ Global SLAM (xử lý 5 nodes/s)
                                          │
                              Queue tăng dần ───→ ❌ Constraint search
                                                     bị trễ
                                                  ❌ Loop closure
                                                     không kịp
                                                  ❌ Drift tích lũy
                                                     giữa submaps
```

**Hệ quả**:
- Local SLAM **không bị ảnh hưởng** — vẫn real-time
- Nhưng pose graph **không được optimize** → drift giữa submaps không được sửa
- Khi Global SLAM bắt kịp → pose graph optimization sẽ "nhảy" → pose correction đột ngột

**Mitigation**:
- Tăng `optimize_every_n_nodes` → giảm tần suất optimize
- Giảm `global_sampling_ratio` → bớt constraint search
- Giảm `global_constraint_search_after_n_seconds` → tăng khoảng cách giữa global searches

### 5.4 C# Port — GC Pause Risk

```
.NET Garbage Collection Impact:

Normal:  [scan1][scan2][scan3][scan4][scan5][scan6]
          80ms   75ms   85ms   70ms   82ms   78ms   ✓ All < 100ms

With GC: [scan1][scan2][scan3  ][GC ][scan4     ][scan5][scan6]
          80ms   75ms   45ms   50ms  135ms(!)     82ms   78ms
                              ↑                    ↑
                        GC pause              scan4 bị trễ
                        giữa pipeline          vì chờ scan3+GC
```

**Vấn đề**: .NET GC có thể pause **tất cả threads** (stop-the-world) trong 10-50ms. Nếu xảy ra giữa Local SLAM pipeline → vượt 100ms deadline.

**Mitigation strategies cho C# port**:

| Strategy | Effort | Hiệu quả |
|----------|--------|-----------|
| **GC tuning** — Server GC mode, low-latency settings | Thấp | Trung bình — giảm GC pause nhưng không loại bỏ |
| **Object pooling** — reuse objects, giảm allocation | Trung bình | Cao — ít object mới → ít GC trigger |
| **Struct thay class** — value types cho hot path | Trung bình | Cao — không heap allocation → không GC |
| **ArrayPool/MemoryPool** — pool cho arrays lớn | Thấp | Trung bình — giảm LOH (Large Object Heap) collection |
| **Unmanaged memory** — `unsafe` cho scan data | Cao | Cao nhất — bypass GC hoàn toàn |

> [!IMPORTANT]
> **Khuyến nghị cho Phenikaa-X**: Bắt đầu với **GC Server mode + Object pooling** (effort thấp-trung bình). Đo GC pause bằng `GC.RegisterForFullGCNotification` hoặc ETW events. Nếu vẫn vượt deadline → chuyển scan data sang **unmanaged memory** (chỉ hot path, không cần toàn bộ).

---

## 6. Pure Localization Runtime

Pure Localization là chế độ vận hành chính của AMR sau khi đã có map. Hiểu rõ runtime behavior giúp tune hiệu quả.

### 6.1 Khởi động

```
Pure Localization Startup:

1. Load .pbstream file
   ├── Frozen trajectory (tất cả poses)
   ├── Frozen submaps (probability grids)
   └── Frozen constraints

2. Bắt đầu nhận sensor data
   ├── Local SLAM: scan matching vs frozen submaps + live submaps
   └── Chưa có inter-trajectory constraints

3. Global constraint search
   ├── Trigger sau global_constraint_search_after_n_seconds
   ├── FastCorrelativeScanMatcher: live scans vs ALL frozen submaps
   └── Tìm match → tạo inter-trajectory constraint → biết robot ở đâu trên map

4. Localization ổn định
   ├── Constraint tốt → pose graph optimization link live → frozen
   └── Robot biết vị trí chính xác trên map gốc
```

**Thời gian startup**: Phụ thuộc vào:
- Kích thước map (nhiều frozen submaps → search lâu hơn)
- Chất lượng initial pose (nếu có hint → nhanh hơn)
- `min_score` threshold (cao → cần match tốt hơn → lâu hơn)

### 6.2 Constraint Search — CPU Trade-off

Đây là **khác biệt lớn nhất** giữa Pure Localization và SLAM mode về CPU:

```
SLAM Mode:
  Live scan ──→ Search constraint với submaps GẦN NHAU
                (vài submaps, dựa trên khoảng cách)
                → Nhanh, nhẹ

Pure Localization:
  Live scan ──→ Search constraint với TẤT CẢ frozen submaps
                (có thể hàng trăm submaps trong warehouse lớn!)
                → Tốn CPU, đặc biệt khi map lớn
```

**Tuning để giảm CPU**:
- `global_sampling_ratio` (default 0.003): Tỉ lệ nodes thực sự chạy constraint search. Giảm → bớt CPU, nhưng constraint ít hơn
- `global_constraint_search_after_n_seconds` (default 10): Thời gian chờ giữa 2 lần global search. Tăng → bớt CPU
- `optimize_every_n_nodes`: Trong pure localization, **nên giảm mạnh** (1-5 thay vì 90) vì chỉ optimize live nodes vs frozen map → optimization nhanh

### 6.3 So sánh Runtime: SLAM vs Pure Localization

| Aspect | SLAM Mode | Pure Localization |
|--------|-----------|-------------------|
| **Submap creation** | Tạo liên tục, tất cả active | Tạo + trim (sliding window) |
| **Frozen submaps** | Không có | Load từ .pbstream (read-only) |
| **Constraint search** | Submaps gần nhau | Live scans vs ALL frozen submaps |
| **Optimization scope** | Toàn bộ trajectory | Frozen fixed, optimize live only |
| **Memory** | Tăng liên tục | Bounded (frozen + sliding window) |
| **CPU pattern** | Tăng theo map size | Constraint search nặng, optimization nhẹ |
| **Output** | Map + trajectory | Trajectory only |

---

## 7. Parameter Dependency Map

Các parameter trong Cartographer **không độc lập** — thay đổi một cái thường cần adjust cái khác. Hiểu dependency giúp tune có hệ thống thay vì mò ngẫu nhiên.

### 7.1 Dependency Chains

```
Chain 1: Scan Quality
──────────────────────────────────────────────────
[voxel_filter_size] ──→ [số điểm sau filter]
                              │
                    ┌─────────┴─────────┐
                    ▼                   ▼
          [scan matching quality]  [scan matching speed]
          size nhỏ → nhiều điểm   size nhỏ → chậm hơn
          → match chính xác hơn   → risk vượt 100ms

Chain 2: Submap Size
──────────────────────────────────────────────────
[num_range_data] ──→ [submap size]
                          │
                ┌─────────┴─────────┐
                ▼                   ▼
     [drift trong submap]    [loop closure search area]
     lớn → drift nhiều hơn  lớn → search window rộng hơn
     → loop closure kém     → CPU nặng hơn

Chain 3: Weight Balance (CHỈ TỈ LỆ TƯƠNG ĐỐI CÓ Ý NGHĨA)
──────────────────────────────────────────────────
[occupied_space_weight] ←→ [translation_weight] ←→ [rotation_weight]

  Ví dụ: (1.0, 10.0, 40.0) tương đương (0.1, 1.0, 4.0)
  → Chỉ tỉ lệ giữa 3 weights quyết định behavior

  occupied cao / translation thấp:
    → Tin scan matching hơn → có thể nhảy xa khỏi initial guess
  translation cao / occupied thấp:
    → Tin initial guess hơn → scan matching ít ảnh hưởng

Chain 4: Free Space
──────────────────────────────────────────────────
[missing_data_ray_length] ──→ [free space trong submap]
                                      │
                                      ▼
                             [constraint quality]
                             Free space rõ → constraint tốt hơn
                             (phân biệt occupied vs free chính xác)

Chain 5: IMU → Initial Guess
──────────────────────────────────────────────────
[imu_gravity_time_constant] ──→ [orientation stability]
                                       │
                                       ▼
                              [scan matching initial guess quality]
                              Orientation sai → initial guess xoay lệch
                              → Ceres converge sai hoặc chậm

Chain 6: Global SLAM Frequency
──────────────────────────────────────────────────
[optimize_every_n_nodes] ──→ [global SLAM frequency]
                                    │
                          ┌─────────┴─────────┐
                          ▼                   ▼
                    [latency ←→ accuracy]   [CPU usage]
                    thường xuyên → nhanh    thường xuyên → nặng
                    sửa drift, CPU nặng     hơn
```

### 7.2 Tuning Strategy — Có Hệ Thống

Thay vì mò ngẫu nhiên, tuning theo thứ tự dependency:

```
Step 1: Đảm bảo scan quality (voxel filter)
    → Kiểm tra số điểm sau filter, pipeline < 100ms
    │
Step 2: Tune scan matching weights
    → Bắt đầu từ default, adjust tỉ lệ dựa trên kết quả
    │
Step 3: Tune submap size (num_range_data)
    → Cân bằng drift vs search area
    │
Step 4: Tune Global SLAM frequency
    → Cân bằng CPU vs accuracy
    │
Step 5: Fine-tune IMU parameters
    → imu_gravity_time_constant, IMU weight trong motion model
```

> [!NOTE]
> **Phenikaa-X**: Sàn epoxy → giảm odometry weight (`odometry_rotation_weight → 0` trên sàn trơn). Điều này ảnh hưởng Chain 3 (weight balance) và Chain 5 (initial guess quality) — cần bù bằng IMU weight cao hơn hoặc bật correlative scan matcher.

---

## 8. Từ Signals đến Resilience

### Cartographer Cung Cấp Gì — và KHÔNG Cung Cấp Gì

Sau khi hiểu runtime pipeline, điều quan trọng nhất cần nhận ra:

**Cartographer cung cấp signals:**
- Scan match score (Ceres residual — khớp tốt hay tệ)
- Constraint count và age (có tìm được constraint không, bao lâu rồi)
- Scan matching latency (pipeline có kịp real-time không)
- Pose output (vị trí robot)

**Cartographer KHÔNG cung cấp:**
- State machine (Tracking → Degraded → Lost)
- Kidnapped robot detection
- Automatic recovery mechanism
- Confidence level / quality metric chuẩn hóa
- Fleet Management integration signals

Đây là gap quan trọng cho production AMR. Cartographer là **localization engine**, không phải **localization system**. Ứng dụng thực cần thêm application layer bọc ngoài.

> **Đọc tiếp:** [Layer 4b — Localization Resilience](localization-resilience.md) — cách xây dựng application layer bao gồm state machine, kidnapped detection, recovery strategies, và Phenikaa-X specific thresholds.

---

## Glossary

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **OrderedMultiQueue** | Hệ thống hàng đợi đa sensor, dispatch theo thứ tự timestamp. Đảm bảo Cartographer xử lý data đúng chronological order | Collator, Sensor synchronization |
| **Collator** | Module nhận sensor data thô, đưa vào OrderedMultiQueue. Interface giữa hardware/driver và SLAM pipeline | OrderedMultiQueue |
| **last_dispatched_time** | Timestamp của data cuối cùng đã dispatch. Mọi data sau phải > giá trị này, nếu không → assertion failure | OrderedMultiQueue, Clock sync |
| **Bandpass filter** | Lọc range data: giữ điểm trong khoảng [min_range, max_range]. Loại nhiễu gần (robot thấy chính nó) và xa (không đáng tin) | min_range, max_range |
| **Voxel filter** | Chia không gian thành voxels, giữ 1 điểm/voxel. Giảm density đều, kiểm soát số điểm cho scan matching | voxel_filter_size, Adaptive filter |
| **Adaptive voxel filter** | Voxel filter tự điều chỉnh kích thước voxel để đạt target số điểm. Đảm bảo scan matching quality nhất quán | min_num_points, max_length |
| **Motion filter** | Bỏ scan nếu robot di chuyển ít hơn threshold (distance, angle, time). Giảm tải khi robot đứng yên | max_distance_meters, max_angle_radians |
| **Pose extrapolator** | Module dự đoán pose giữa 2 LiDAR scan dùng IMU + odometry. Cung cấp initial guess cho CeresScanMatcher | IMU tracker, Fallback hierarchy |
| **ImuTracker** | Component bên trong PoseExtrapolator. Tích phân IMU angular velocity → rotation estimate, ước lượng gravity direction | imu_gravity_time_constant |
| **Probability grid** | Lưới ô vuông, mỗi cell chứa log-odds occupied. Cập nhật Bayesian qua hits (tăng) và misses (giảm) | Submap, Occupancy grid |
| **Submap freeze** | Trạng thái read-only khi submap đã nhận đủ scan (num_range_data). Trở thành reference cho constraint search | num_range_data, Global SLAM |
| **Two-submap overlap** | Cartographer luôn duy trì 2 active submaps — đảm bảo coverage liên tục tại ranh giới giữa submaps | Submap lifecycle |
| **PureLocalizationTrimmer** | Module giữ sliding window submaps trong pure localization mode. Xóa submaps cũ → memory bounded | max_submaps_to_keep |
| **Thread-safe queue** | Queue giao tiếp giữa Local SLAM (producer) và Global SLAM (consumer). Local SLAM không bao giờ chờ Global SLAM | Threading model |
| **GC pause** | .NET Garbage Collection tạm dừng tất cả threads. Risk cho C# port: vượt 100ms scan deadline | Object pooling, Server GC |

---

> **Đọc tiếp:** [Layer 4b — Localization Resilience](localization-resilience.md) (state machine, kidnapped detection, recovery) | [Layer 5 — Ceres Optimization](ceres-optimization.md) (cost function, auto-differentiation, C# port)
> **Quay lại:** [Layer 3 — SLAM Implementation](slam-implementation.md) | [Layer 2 — SLAM Building Blocks](slam-building-blocks.md)
