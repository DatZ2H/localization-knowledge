# Localization Resilience: Từ Signals đến Production Safety

> **Đối tượng:** Team Software (implement state machine, thresholds) và BA/Solution (hiểu giới hạn hệ thống, trao đổi với khách).
> **Mục tiêu:** Hiểu Cartographer **không có state machine** hay kidnapped detection → team phải tự xây application layer. File này cung cấp framework: signals, detection, recovery, và implementation guide.
> **Prerequisite:** Đã đọc [Layer 4 — SLAM Runtime Pipeline](slam-runtime-pipeline.md) (cần hiểu pipeline và signals).
> **Đọc trong:** 25-35 phút.
> **Phiên bản:** 2026-03-17 | **Phenikaa-X context:** Cartographer C#/.NET, differential drive, 2D LiDAR + IMU + Encoders, sàn epoxy.

---

## Table of Contents

1. [System Lifecycle — 5 States](#1-system-lifecycle--5-states)
2. [Confidence Signals từ Cartographer](#2-confidence-signals-từ-cartographer)
3. [Kidnapped Robot Problem](#3-kidnapped-robot-problem)
4. [Detection Heuristics](#4-detection-heuristics)
5. [Recovery Strategies](#5-recovery-strategies)
6. [Application Layer Implementation](#6-application-layer-implementation)
7. [Phenikaa-X Specific](#7-phenikaa-x-specific)
8. [So Sánh Resilience: Cartographer vs AMCL](#8-so-sánh-resilience-cartographer-vs-amcl)

---

## 1. System Lifecycle — 5 States

Cartographer không có state machine nội bộ. Đây là **application-layer state machine** mà team cần tự implement để quản lý lifecycle localization:

```
                    ┌───────────────┐
                    │  INITIALIZING │ ← Khởi động, load map,
                    │               │   chờ global constraint
                    └───────┬───────┘
                            │ constraint tốt
                            ▼
          timeout     ┌───────────────┐     score thấp
     ┌────────────────│   TRACKING    │──────liên tục──────┐
     │                │   (normal)    │                     │
     │                └───────┬───────┘                     │
     │                        │                             ▼
     │                  score giảm               ┌───────────────┐
     │                  nhẹ / intermittent        │    DEGRADED   │
     │                        │                   │               │
     │                        ▼                   └───────┬───────┘
     │               ┌───────────────┐                    │ score rất thấp
     │               │   DEGRADED    │                    │ + constraint fail
     │               │               │                    ▼
     │               └───────┬───────┘           ┌───────────────┐
     │                       │ recovery           │     LOST      │
     │                       ▼                    │               │
     │               ┌───────────────┐           └───────┬───────┘
     │               │   TRACKING    │                    │
     │               └───────────────┘                    │ operator / auto
     │                                                    ▼
     │                                           ┌───────────────┐
     └──────────────────────────────────────────→│   RECOVERY    │
                                                 │               │
                                                 └───────┬───────┘
                                                         │ success
                                                         ▼
                                                 ┌───────────────┐
                                                 │   TRACKING    │
                                                 └───────────────┘
```

### State Definitions

| State | Ý nghĩa | Robot behavior | Fleet Management |
|-------|---------|----------------|------------------|
| **INITIALIZING** | Đang load map, chờ localization hội tụ | Đứng yên hoặc quay tại chỗ chậm | Chưa nhận task |
| **TRACKING** | Localization ổn định, confidence cao | Hoạt động bình thường | Nhận và thực hiện task |
| **DEGRADED** | Localization có signal bất thường nhưng chưa chắc mất | Giảm tốc độ, tránh hành lang hẹp | Hoàn thành task hiện tại, không nhận mới |
| **LOST** | Localization gần như chắc chắn sai | Dừng ngay lập tức | Báo lỗi, cần intervention |
| **RECOVERY** | Đang cố khôi phục localization | Dừng hoặc quay chậm tại chỗ | Chờ recovery hoàn thành |

### State Transitions — Trigger Conditions

| Transition | Trigger | Threshold (ví dụ) |
|------------|---------|-------------------|
| INITIALIZING → TRACKING | Có ≥ 2 inter-trajectory constraints tốt | score > 0.6 |
| TRACKING → DEGRADED | Score trung bình giảm dưới threshold | avg_score < 0.5 trong 5s |
| DEGRADED → TRACKING | Score phục hồi | avg_score > 0.55 trong 3s |
| DEGRADED → LOST | Score rất thấp liên tục + constraint failure | avg_score < 0.3 trong 10s |
| LOST → RECOVERY | Tự động hoặc operator trigger | — |
| RECOVERY → TRACKING | Recovery thành công | New constraint score > 0.6 |
| RECOVERY → LOST | Recovery thất bại | Timeout hoặc score vẫn thấp |
| Any → INITIALIZING | System restart | — |

> [!IMPORTANT]
> Các threshold trên là **ví dụ khởi đầu** — cần calibrate cho môi trường cụ thể. Mỗi warehouse/nhà máy sẽ có baseline khác nhau. Xem [Section 7: Phenikaa-X Specific](#7-phenikaa-x-specific) cho khuyến nghị cụ thể.

---

## 2. Confidence Signals từ Cartographer

Cartographer không output "confidence score" trực tiếp. Nhưng application layer có thể **derive confidence** từ nhiều signals nội bộ:

### 2.1 Scan Match Score (Ceres Residual)

**Signal chính** — phản ánh scan khớp map tốt đến đâu.

```
CeresScanMatcher output:
  summary.final_cost → total residual sau optimization

Diễn giải:
  Cost thấp → scan khớp tốt → localization đáng tin
  Cost cao  → scan không khớp → có thể sai vị trí

Cách dùng:
  score = 1.0 / (1.0 + summary.final_cost)   ← normalize về [0, 1]
  hoặc: trực tiếp dùng cost, so sánh với baseline
```

**Cẩn trọng**: Cost phụ thuộc vào:
- Số điểm scan (nhiều điểm → cost tổng lớn hơn)
- Weights (occupied_space_weight cao → cost lớn hơn)
- Môi trường (khu vực ít features → cost baseline cao hơn)

→ Cần **calibrate baseline** cho từng environment/config trước khi dùng làm confidence.

### 2.2 Constraint Count và Age

```
Signals từ Global SLAM:

constraint_count:
  Số constraints tìm được giữa live submaps và frozen map
  Nhiều constraints + spread across nhiều frozen submaps → localization tốt
  Ít hoặc 0 constraints → có thể mất localization

constraint_age:
  Thời gian kể từ constraint gần nhất
  Age lớn → lâu không confirm vị trí → confidence giảm

constraint_score:
  Score của FastCorrelativeScanMatcher khi tìm constraint
  Score cao → match tốt → vị trí chính xác
  Score thấp (gần min_score) → match nghi ngờ
```

### 2.3 Scan Matching Latency

```
latency = time_after_scan_matching - time_scan_received

Normal: 30-80ms (tùy hardware)
Warning: > 100ms liên tục → pipeline không kịp
Critical: > 200ms → data cũ, localization bị trễ

Latency tăng đột ngột có thể do:
  - GC pause (C# port)
  - CPU contention (Global SLAM chiếm resource)
  - Scan matching không converge (nhiều iterations)
```

### 2.4 Pose Covariance Proxy

Cartographer **không output covariance matrix** trực tiếp (khác AMCL có covariance). Nhưng có thể ước lượng:

```
Proxy 1: Ceres Hessian tại điểm hội tụ
  → Nghịch đảo Hessian ≈ covariance matrix
  → Cần extract từ Ceres solver summary
  → Implementation effort: trung bình

Proxy 2: Score variation
  → Chạy scan matching tại nhiều pose gần nhau
  → Score thay đổi ít → flat cost surface → uncertainty cao
  → Score thay đổi nhiều → sharp minimum → uncertainty thấp
  → Implementation effort: cao (tốn CPU)

Proxy 3: Constraint spread
  → Constraints match với nhiều frozen submaps khác nhau → confidence cao
  → Constraints chỉ match 1 submap → ambiguous position
  → Implementation effort: thấp
```

### Signal Summary Table

| Signal | Lấy từ đâu | Tần suất | Ý nghĩa |
|--------|------------|----------|---------|
| Scan match cost | CeresScanMatcher::Match() output | Mỗi scan (10Hz) | Chất lượng match cục bộ |
| Constraint score | FastCorrelativeScanMatcher output | Mỗi vài giây (global search) | Chất lượng match toàn cục |
| Constraint count | Pose graph | Cập nhật khi có constraint mới | Độ phủ localization |
| Constraint age | Pose graph + clock | Liên tục | Freshness localization |
| Pipeline latency | Timestamp delta | Mỗi scan | Health pipeline |
| Ceres iterations | Solver summary | Mỗi scan | Difficulty of match |

---

## 3. Kidnapped Robot Problem

### 3.1 Định nghĩa mở rộng

Layer 1 đã giới thiệu: robot bị di chuyển đột ngột mà không biết. Trong production AMR, "kidnapped" không chỉ nghĩa đen — bao gồm nhiều tình huống:

| Tình huống | Cơ chế | Tần suất | Nghiêm trọng |
|------------|--------|----------|---------------|
| **Đẩy robot bằng tay** | Operator di chuyển robot khi bảo trì/sắp xếp | Thường xuyên | Cao — robot nghĩ ở vị trí cũ |
| **Wheel slip tích lũy** | Sàn epoxy + xoay nhiều → drift dần không phát hiện | Liên tục | Cao — drift từ từ, khó phát hiện |
| **Môi trường thay đổi** | Pallet mới/di chuyển → features thay đổi → scan matching confused | Hàng ngày | Trung bình — partial, không hoàn toàn lost |
| **Restart tại vị trí mới** | Robot tắt nguồn, được đặt chỗ khác, bật lại | Ít | Cao — hoàn toàn không biết ở đâu |
| **Multi-floor** | Robot lên thang máy → floor khác, map khác | Hiếm | Rất cao — cần switch map |
| **Sensor failure** | LiDAR bị che/hỏng → scan matching thất bại | Hiếm | Rất cao — mất input chính |

### 3.2 Tại Sao Cartographer Không Phát Hiện

Cartographer thiết kế cho **SLAM** (xây map), không cho **production localization monitoring**:

1. **Không có "expected score" baseline** — không biết score "bình thường" là bao nhiêu
2. **Scan matching luôn output kết quả** — Ceres luôn converge (dù kết quả sai), không output "failed"
3. **Global SLAM chậm** — constraint search chạy background, phát hiện inconsistency trễ vài giây
4. **Không có explicit fail state** — pipeline tiếp tục chạy dù localization đã sai

So sánh với GPS: GPS output "fix quality" (2D, 3D, DGPS) — Cartographer không có tương đương.

---

## 4. Detection Heuristics

Vì Cartographer không phát hiện tự động, application layer cần implement **heuristics** từ signals:

### 4.1 Score-Based Detection

```
Heuristic 1: Score Trung Bình Giảm

score_window = moving_average(scan_match_scores, window=50)  # ~5s ở 10Hz

if score_window < DEGRADED_THRESHOLD:
    transition → DEGRADED

if score_window < LOST_THRESHOLD for > LOST_DURATION:
    transition → LOST

Lưu ý: Cần TRUNG BÌNH, không phải 1 scan
→ 1 scan score thấp có thể do: environment đổi 1 frame,
   scan bị partial (robot quẹo), dynamic object che
→ LIÊN TỤC thấp → vấn đề thực sự
```

### 4.2 Constraint-Based Detection

```
Heuristic 2: Constraint Failure

time_since_last_constraint = now - last_good_constraint_time

if time_since_last_constraint > CONSTRAINT_TIMEOUT:
    → Lâu không confirm vị trí với map gốc
    → Tăng mức nghi ngờ

if constraint_count_in_window(last_30s) == 0:
    → Không tìm được constraint nào trong 30s
    → Rất có thể đã lost
```

### 4.3 Residual Spike Detection

```
Heuristic 3: Ceres Residual Spike

residual_current = ceres_summary.final_cost
residual_baseline = moving_average(residuals, window=200)

if residual_current > residual_baseline × SPIKE_FACTOR:
    → Đột ngột không khớp → có thể bị kidnapped
    → Kết hợp với heuristic 1, 2 để confirm

Spike Factor thường = 3-5×
→ 3× = nhạy (nhiều false positive khi environment dynamic)
→ 5× = conservative (ít false positive, có thể miss gradual drift)
```

### 4.4 Combined Confidence Score

Kết hợp nhiều heuristics thành 1 score tổng hợp:

```
confidence = w1 × normalize(scan_match_score)
           + w2 × normalize(constraint_freshness)
           + w3 × normalize(constraint_count)
           + w4 × normalize(1 / latency)

Với:
  w1 = 0.4  (scan match quan trọng nhất — real-time)
  w2 = 0.3  (constraint freshness — confirm toàn cục)
  w3 = 0.2  (constraint count — coverage)
  w4 = 0.1  (latency — health check)

State transitions dựa trên confidence:
  confidence > 0.7  → TRACKING
  0.4 < confidence ≤ 0.7 → DEGRADED
  confidence ≤ 0.4  → LOST (sau duration check)
```

> [!NOTE]
> Weights và thresholds trên là **starting point**. Cần thu thập data thực từ robot chạy trong nhà máy → calibrate. Mỗi environment có profile khác nhau: warehouse rộng feature nhiều vs hành lang dài feature ít sẽ có baseline confidence rất khác.

---

## 5. Recovery Strategies

Khi robot ở trạng thái LOST, có 3 chiến lược khôi phục:

### 5.1 Strategy A: Restart Trajectory (Cartographer Native)

```
Cơ chế:
1. Dừng trajectory hiện tại
2. Start trajectory mới trên cùng frozen map
3. Cartographer chạy global constraint search (FastCorrelativeScanMatcher)
4. Search toàn bộ frozen map → tìm vị trí khớp nhất
5. Nếu tìm được (score > min_score) → localization restored

Ưu điểm:
  ✅ Dùng cơ chế sẵn có của Cartographer
  ✅ Search toàn bộ map → tìm được dù robot ở đâu
  ✅ Không cần thêm infrastructure

Nhược điểm:
  ❌ Chậm (10-60s tùy map size) — search hàng trăm submaps
  ❌ Robot phải đứng yên hoặc quay chậm trong khi search
  ❌ Có thể fail nếu environment quá khác map gốc
  ❌ Tốn CPU — ảnh hưởng performance hệ thống
```

### 5.2 Strategy B: AMCL Song Song (Particle Filter Recovery)

```
Cơ chế:
1. Maintain AMCL instance song song (dormant khi TRACKING)
2. Khi LOST: activate AMCL với particles phân bố rộng
3. AMCL converge nhanh hơn Cartographer global search cho recovery
4. Khi AMCL converge → dùng AMCL pose làm initial hint cho Cartographer
5. Restart Cartographer trajectory với initial pose từ AMCL

Ưu điểm:
  ✅ AMCL designed cho global localization → recovery nhanh hơn
  ✅ Random particle injection → handle kidnapped tốt
  ✅ Nhẹ hơn Cartographer full global search

Nhược điểm:
  ❌ Cần implement AMCL trong C# — effort lớn
  ❌ 2 hệ thống localization → phức tạp, maintain nhiều hơn
  ❌ AMCL cần occupancy grid map → convert từ Cartographer pbstream
  ❌ AMCL accuracy thấp hơn → chỉ dùng làm initial hint
```

### 5.3 Strategy C: Landmark-Based Reset (QR/Reflector)

```
Cơ chế:
1. Đặt QR codes hoặc reflectors tại vị trí cố định (docking stations, intersections)
2. Khi LOST: robot di chuyển về vùng có landmark (nếu biết hướng gần đúng)
   hoặc: operator đẩy robot đến gần landmark
3. Camera/sensor detect landmark → vị trí chính xác
4. Dùng landmark position làm initial pose → restart trajectory

Ưu điểm:
  ✅ Rất nhanh — không cần search, có vị trí chính xác ngay
  ✅ Đơn giản implement — chỉ cần detect + lookup table
  ✅ Tin cậy — landmark position là ground truth

Nhược điểm:
  ❌ Cần infrastructure (gắn marker, calibrate vị trí)
  ❌ Robot phải đến được gần landmark — nếu hoàn toàn lost thì sao?
  ❌ Landmark bị che/hỏng → không dùng được
  ❌ Chi phí deploy + maintain markers
```

### So Sánh Recovery Strategies

| Tiêu chí | A: Restart Trajectory | B: AMCL Song Song | C: Landmark Reset |
|-----------|----------------------|-------------------|-------------------|
| **Thời gian recovery** | 10-60s | 5-20s | 1-5s |
| **Cần infrastructure** | Không | Không | Có (markers) |
| **Implementation effort** | Thấp (có sẵn) | Cao (implement AMCL) | Trung bình (camera + lookup) |
| **Tin cậy** | Trung bình | Trung bình-Cao | Cao (nếu có marker) |
| **Map size ảnh hưởng** | Có (chậm hơn) | Ít | Không |

> [!NOTE]
> **Khuyến nghị Phenikaa-X**: Bắt đầu với **Strategy A** (sẵn có, không cần thêm gì). Nếu recovery time không chấp nhận được → thêm **Strategy C** tại docking stations (robot thường quay về dock khi có vấn đề). Strategy B là option dài hạn nếu cần robust recovery ở mọi nơi.

---

## 6. Application Layer Implementation

### 6.1 State Machine Pseudocode

```
class LocalizationMonitor:
    state = INITIALIZING
    score_buffer = RingBuffer(capacity=50)      # ~5s ở 10Hz
    last_good_constraint_time = now()
    recovery_start_time = null

    # Gọi mỗi khi có scan match result
    on_scan_match(result):
        score_buffer.add(result.score)
        avg_score = score_buffer.average()

        match state:
            case INITIALIZING:
                if has_good_constraints(min_count=2, min_score=0.6):
                    transition(TRACKING)
                elif elapsed(start_time) > INIT_TIMEOUT:
                    transition(RECOVERY)

            case TRACKING:
                if avg_score < DEGRADED_THRESHOLD:
                    transition(DEGRADED)

            case DEGRADED:
                if avg_score > TRACKING_THRESHOLD:
                    transition(TRACKING)
                elif avg_score < LOST_THRESHOLD
                     and duration_in_state > LOST_CONFIRM_DURATION:
                    transition(LOST)

            case LOST:
                stop_robot()
                notify_fleet_management("LOCALIZATION_LOST", robot_id)
                transition(RECOVERY)

            case RECOVERY:
                if recovery_succeeded():
                    transition(TRACKING)
                elif elapsed(recovery_start_time) > RECOVERY_TIMEOUT:
                    notify_operator("RECOVERY_FAILED", robot_id)
                    # Chờ operator intervention

    # Gọi khi Global SLAM tìm được constraint
    on_constraint_found(constraint):
        if constraint.score > MIN_CONSTRAINT_SCORE:
            last_good_constraint_time = now()

    # Gọi định kỳ (mỗi 1s)
    on_periodic_check():
        constraint_age = now() - last_good_constraint_time
        if constraint_age > CONSTRAINT_STALE_THRESHOLD:
            if state == TRACKING:
                transition(DEGRADED)

    transition(new_state):
        log(f"Localization state: {state} → {new_state}")
        emit_event(StateChanged(old=state, new=new_state))
        state = new_state
        if new_state == RECOVERY:
            recovery_start_time = now()
            start_recovery()
```

### 6.2 Fleet Management Integration

```
Localization State ──→ Fleet Management Behavior:

TRACKING:
  ├── Robot nhận task bình thường
  ├── Navigation ở tốc độ full
  └── Status: GREEN

DEGRADED:
  ├── Không nhận task MỚI
  ├── Hoàn thành task hiện tại (nếu gần xong)
  ├── Navigation giảm tốc 50%
  ├── Tránh path hẹp (margin lớn hơn)
  └── Status: YELLOW + alert dashboard

LOST:
  ├── Cancel task hiện tại
  ├── Robot dừng ngay
  ├── FMS re-route tasks cho robot khác
  └── Status: RED + notification operator

RECOVERY:
  ├── Robot không nhận task
  ├── FMS coi robot là offline tạm thời
  └── Status: ORANGE + monitoring
```

### 6.3 Operator Notification

```
Alert Levels:

INFO:  "Robot R-03 → DEGRADED" (tự xử lý, theo dõi)
WARN:  "Robot R-03 → RECOVERY" (đang cố khôi phục, có thể cần giúp)
ERROR: "Robot R-03 RECOVERY FAILED — cần operator intervention"
       + Vị trí cuối biết (last known good pose)
       + Đề xuất: "Đẩy robot đến marker gần nhất tại [vị trí]"
```

---

## 7. Phenikaa-X Specific

### 7.1 Sàn Epoxy — False Degraded Problem

Sàn epoxy tạo ra tình huống đặc biệt: **wheel slip gây score drop tạm thời** — nhưng localization thực tế vẫn ổn.

```
Scenario: Robot xoay tại chỗ trên sàn epoxy

Encoder:    bánh trái quay 180° + bánh phải quay -180° → θ = 90°
Thực tế:    bánh slip → θ thực = 70°
IMU:        θ = 71° (chính xác)
Extrapolator: dùng IMU rotation → initial guess tốt

CeresScanMatcher:
  Initial guess từ IMU: θ = 71° (gần đúng)
  Ceres optimize → θ = 70.5° (chính xác) ✓
  NHƯNG: cost hơi cao vì scan bị distort nhẹ (robot chưa dừng hẳn)

Score drop:  0.65 → 0.50 → 0.55 → 0.63  (tạm thời)
                         ↑
              False trigger cho DEGRADED nếu threshold quá nhạy
```

**Giải pháp**: Dùng **duration-based transition**, không phải single-score threshold:
- Score < 0.5 **trong 1-2s** khi xoay → bình thường trên sàn epoxy
- Score < 0.5 **trong 5s+** → thực sự degraded
- Score < 0.3 **trong 3s+** → thực sự lost

### 7.2 Thresholds Khuyến Nghị cho Phenikaa-X

| Parameter | Giá trị đề xuất | Lý do |
|-----------|-----------------|-------|
| `DEGRADED_THRESHOLD` | 0.45 (thấp hơn standard 0.5) | Sàn epoxy baseline score thấp hơn |
| `LOST_THRESHOLD` | 0.25 | Dưới mức này → gần chắc chắn sai |
| `LOST_CONFIRM_DURATION` | 8s (dài hơn standard 5s) | Cho phép recovery tự nhiên sau wheel slip |
| `TRACKING_THRESHOLD` | 0.50 (hysteresis) | Cao hơn DEGRADED để tránh oscillation |
| `CONSTRAINT_STALE_THRESHOLD` | 30s | Pure localization mode — constraint search chậm hơn |
| `RECOVERY_TIMEOUT` | 60s | Map nhà máy lớn → search lâu |
| `score_window_size` | 50 (~5s ở 10Hz) | Trung bình đủ dài để lọc transient |

> [!IMPORTANT]
> Các giá trị trên là **starting point**. Quy trình calibrate:
> 1. Cho robot chạy bình thường 1 giờ → thu thập score distribution
> 2. Xác định baseline: mean ± std deviation
> 3. DEGRADED = mean - 2σ, LOST = mean - 4σ
> 4. Test kidnapped scenario → verify detection time < 10s
> 5. Test wheel slip scenario → verify không false trigger

### 7.3 Differential Drive — Tình Huống Rủi Ro Cao

Differential drive (2 bánh độc lập) có 3 tình huống dễ gây vấn đề localization trên sàn epoxy:

| Tình huống | Rủi ro | Mitigation |
|------------|--------|------------|
| **Xoay tại chỗ** (spin) | Cả 2 bánh quay ngược → slip cao nhất | Giảm tốc độ xoay, tăng `LOST_CONFIRM_DURATION` |
| **Tăng tốc đột ngột** | 1 bánh slip → heading sai | Giới hạn gia tốc (acceleration limiting) |
| **Mang tải nặng** | Trọng lượng lệch → 1 bánh slip nhiều hơn | Calibrate odometry cho từng mức tải |

### 7.4 Multi-Floor Scenario

Nếu nhà máy có nhiều tầng với thang máy:

```
Floor 1: map_floor1.pbstream
Floor 2: map_floor2.pbstream

Khi robot vào thang máy:
1. Detect thang máy (sensor/landmark/FMS command)
2. Transition → INITIALIZING
3. Dừng trajectory hiện tại
4. Load map mới cho floor đích
5. Start trajectory mới
6. Global constraint search → localize trên floor mới
7. Transition → TRACKING
```

Cần **map switching logic** — phần application layer, không phải Cartographer feature.

---

## 8. So Sánh Resilience: Cartographer vs AMCL

### Feature-by-Feature Comparison

| Feature | Cartographer | AMCL |
|---------|-------------|------|
| **Accuracy (tracking)** | Cao — optimization-based | Trung bình — sampling-based |
| **Self-awareness** | Thấp — không biết mình sai | Cao — particle weight = confidence |
| **Kidnapped detection** | Không có built-in | Có — low particle weight trigger |
| **Recovery mechanism** | Manual restart trajectory | Automatic — random particle injection |
| **Confidence output** | Phải derive từ signals | Trực tiếp — particle spread + weights |
| **State machine** | Không có | Implicit (global → tracking → recovery) |
| **Multi-sensor fusion** | Tích hợp (LiDAR + IMU + Odom) | LiDAR only (cần thêm package cho IMU) |
| **Dynamic environment** | Kém — assumes static map | Tốt hơn — particles tự adjust |
| **Map update** | Có thể (SLAM mode) | Không — map cố định |

### Khi Nào Cần Hybrid Approach

```
Cartographer (primary) + AMCL-like monitoring (secondary):

Cartographer: cung cấp ACCURACY
  → Scan matching + optimization → pose chính xác
  → Multi-sensor fusion → robust trên sàn epoxy
  → Submap architecture → scale cho warehouse lớn

AMCL-inspired layer: cung cấp SELF-AWARENESS
  → Confidence monitoring (particle weight analogue → score monitoring)
  → Kidnapped detection (particle spread analogue → constraint failure)
  → Recovery trigger (random particle injection analogue → trajectory restart)

Kết hợp: Accuracy của Cartographer + Self-awareness từ application layer
```

### Decision Matrix

| Tình huống | Dùng gì |
|------------|---------|
| Robot chạy bình thường, cần accuracy | Cartographer pure localization |
| Cần biết confidence level | Application layer score monitoring |
| Robot bị kidnapped | Application layer detect → Cartographer restart trajectory |
| Recovery nhanh cần thiết | Landmark-based reset hoặc AMCL song song |
| Environment thay đổi thường xuyên | Cartographer SLAM mode chạy lại mapping định kỳ |

> [!NOTE]
> **Phenikaa-X recommendation**: Giữ Cartographer pure localization làm engine chính. Xây application-layer state machine (Section 6) bọc ngoài. Nếu kidnapped là vấn đề thường xuyên (robot bị đẩy hàng ngày), ưu tiên implement landmark-based reset tại docking stations trước khi consider AMCL.

---

## Glossary

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **State machine** | Mô hình trạng thái với transitions rõ ràng. Cartographer không có — application layer phải tự implement | INITIALIZING, TRACKING, DEGRADED, LOST, RECOVERY |
| **Confidence score** | Metric tổng hợp đánh giá chất lượng localization. Derive từ nhiều signals của Cartographer | Scan match score, Constraint count |
| **Kidnapped robot** | Robot bị di chuyển đột ngột mà không biết. Mở rộng: bao gồm wheel slip tích lũy, environment change, restart | Global localization, Recovery |
| **False degraded** | Score giảm tạm thời (do wheel slip, dynamic object) nhưng localization vẫn đúng. Cần duration-based detection để tránh | Sàn epoxy, Differential drive |
| **Hysteresis** | Dùng threshold khác nhau cho transition lên (TRACKING→DEGRADED) và xuống (DEGRADED→TRACKING). Tránh oscillation giữa states | DEGRADED_THRESHOLD vs TRACKING_THRESHOLD |
| **Constraint age** | Thời gian kể từ constraint tốt gần nhất. Age lớn → lâu không confirm vị trí → confidence giảm | Constraint freshness, Stale threshold |
| **Recovery** | Quá trình khôi phục localization sau khi lost. 3 strategies: restart trajectory, AMCL song song, landmark reset | LOST state, Fleet Management |
| **Landmark-based reset** | Dùng marker vật lý (QR, reflector) tại vị trí đã biết để reset pose ngay lập tức. Nhanh nhất nhưng cần infrastructure | Recovery strategy C, Docking station |
| **Baseline calibration** | Thu thập score distribution khi robot chạy bình thường → xác định threshold phù hợp cho environment cụ thể | Threshold tuning, Score monitoring |

---

> **Quay lại:** [Layer 4 — SLAM Runtime Pipeline](slam-runtime-pipeline.md) | [Layer 3 — SLAM Implementation](slam-implementation.md)
> **Liên quan:** [Layer 1 — Localization Fundamentals](fundamentals.md) §Kidnapped Robot | [Layer 5 — Ceres Optimization](ceres-optimization.md) §Scan Match Score
