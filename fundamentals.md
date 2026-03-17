# Localization Fundamentals cho AMR

> **Đối tượng:** Kỹ sư cơ điện tử và Software trong team AMR.
> **Mục tiêu:** Hiểu bức tranh tổng thể về localization — robot biết mình ở đâu bằng cách nào, có những phương pháp gì, sensor nào đóng vai trò gì, và thách thức thực tế trong warehouse/manufacturing.
> **Đọc trong:** 15-20 phút.
> **Phiên bản:** 2026-03-16 | **Phenikaa-X context:** Cartographer C#, differential drive, 2D LiDAR + IMU + Encoders, sàn epoxy.

---

## Mục lục

1. [Localization là gì](#1-localization-là-gì)
2. [Localization vs Mapping vs SLAM](#2-localization-vs-mapping-vs-slam)
3. [Phân loại phương pháp Localization](#3-phân-loại-phương-pháp-localization)
4. [Sensors trong AMR Localization](#4-sensors-trong-amr-localization)
5. [Biểu diễn bản đồ (Map Representations)](#5-biểu-diễn-bản-đồ)
6. [Coordinate Frames và Transforms](#6-coordinate-frames-và-transforms)
7. [Thách thức trong Warehouse/Manufacturing](#7-thách-thức-trong-warehousemanufacturing)
8. [Glossary](#8-glossary)

---

## 1. Localization là gì

**Localization** (định vị) là quá trình robot xác định **pose** — vị trí và hướng — của mình trong một hệ tọa độ tham chiếu. Với AMR hoạt động trên mặt phẳng 2D, pose gồm 3 thành phần:

```
Pose = (x, y, θ)
         │  │  └─ Hướng quay (yaw) quanh trục đứng
         │  └──── Tọa độ y trên mặt phẳng
         └─────── Tọa độ x trên mặt phẳng
```

**Tại sao AMR cần localization:** Mọi tác vụ navigation (path planning, obstacle avoidance, đến đúng trạm sạc/pick-up point) đều bắt đầu từ câu hỏi *"mình đang ở đâu?"*. Sai lệch localization vài cm có thể chấp nhận được khi đi giữa hành lang, nhưng không chấp nhận được khi cần đỗ chính xác vào trạm nạp hoặc lấy hàng.

### Hai chế độ localization

| Chế độ | Mô tả | Khi nào xảy ra |
|--------|-------|----------------|
| **Global localization** | Robot không biết mình ở đâu, phải tìm vị trí từ đầu. Tốn tính toán, cần thời gian hội tụ | Khởi động, sau khi bị di chuyển bằng tay, mất dấu |
| **Tracking** (local localization) | Robot đã biết gần đúng, chỉ theo dõi thay đổi nhỏ. Nhanh, nhẹ | Chế độ hoạt động bình thường |

### Kidnapped robot problem

Tình huống kiểm tra khắt khe nhất: robot đang tracking bình thường, bất ngờ bị **di chuyển đến vị trí khác** mà không biết (ví dụ: kỹ thuật viên bê robot đi bảo trì, hoặc xe nâng đẩy). Robot phải:

1. **Phát hiện** tracking hiện tại sai (dữ liệu sensor không khớp bản đồ)
2. **Hủy** belief cũ
3. **Global localization** lại từ đầu

> **Phenikaa-X:** Trong nhà máy, robot bị di chuyển bằng tay là chuyện thường. Hệ thống localization cần có cơ chế phát hiện và phục hồi, không chỉ tracking đơn thuần.

---

## 2. Localization vs Mapping vs SLAM

Ba khái niệm thường bị nhầm lẫn:

```
┌─────────────────────────────────────────────────────────────┐
│                        SLAM                                 │
│              (Simultaneous Localization                      │
│                    And Mapping)                              │
│                                                             │
│   ┌───────────────────┐   ┌───────────────────┐            │
│   │    Localization    │   │     Mapping       │            │
│   │                   │   │                   │            │
│   │  Input: sensor    │   │  Input: sensor    │            │
│   │    + bản đồ       │   │    + vị trí       │            │
│   │  Output: pose     │   │  Output: bản đồ  │            │
│   └───────────────────┘   └───────────────────┘            │
│                                                             │
│   SLAM giải cả hai đồng thời                               │
│   Input: chỉ sensor data                                   │
│   Output: bản đồ + pose                                    │
└─────────────────────────────────────────────────────────────┘
```

| | Localization | Mapping | SLAM |
|---|---|---|---|
| **Biết gì trước** | Có bản đồ | Biết vị trí | Không biết gì |
| **Tìm gì** | Vị trí robot | Bản đồ môi trường | Cả hai đồng thời |
| **Bài toán** | Đơn giản hơn | Đơn giản hơn | "Con gà và quả trứng" — muốn bản đồ cần biết vị trí, muốn biết vị trí cần bản đồ |
| **Ví dụ thuật toán** | AMCL | Mapping thuần (ít dùng) | Cartographer, SLAM Toolbox |

**SLAM là bài toán khó hơn** vì phải ước lượng đồng thời hai đại lượng phụ thuộc nhau. Tuy nhiên SLAM là cần thiết khi AMR triển khai ở môi trường mới chưa có bản đồ.

**Quy trình thực tế phổ biến:**
1. **SLAM** → tạo bản đồ lần đầu (chạy robot qua toàn bộ khu vực)
2. **Localization** → dùng bản đồ đã tạo để định vị trong vận hành hàng ngày

> **Phenikaa-X:** Team dùng Cartographer (SLAM) để tạo bản đồ. Sau đó có thể chuyển sang localization-only mode (Cartographer pure localization hoặc AMCL) cho vận hành.

---

## 3. Phân loại phương pháp Localization

```
Localization Methods
│
├── 1. Infrastructure-based (cần hạ tầng lắp đặt)
│   ├── Magnetic tape / wire following
│   ├── QR code / ArUco markers
│   ├── Reflector-based (laser triangulation)
│   └── UWB / RFID beacons
│
├── 2. Natural navigation (không cần hạ tầng thêm)
│   ├── LiDAR SLAM  ← Phenikaa-X đang dùng
│   ├── Visual SLAM
│   └── AMCL (localization trên map có sẵn)
│
└── 3. Hybrid (kết hợp)
    ├── LiDAR SLAM + IMU + Encoders  ← Phenikaa-X đang dùng
    ├── SLAM + markers bổ sung
    └── Multi-sensor fusion (EKF/UKF)
```

### 3.1 Infrastructure-based

Yêu cầu lắp đặt hạ tầng vật lý (băng từ, marker, reflector, beacon) trước khi robot hoạt động.

#### Magnetic tape / Wire following

Robot gắn **cảm biến từ** mặt dưới, đi theo đường băng từ dán trên sàn.

- **Độ chính xác:** ±5-10 mm theo đường dẫn
- **Ưu điểm:** Đơn giản, tin cậy, hoạt động mọi điều kiện ánh sáng
- **Nhược điểm:** Cứng nhắc — mọi đường đi phải được định trước. Băng từ hư hỏng do xe nâng/pallet đè. Thay đổi layout = dán lại đường
- **Phân loại:** Đây là AGV truyền thống, không phải AMR

#### QR Code / ArUco Markers

Marker dán trên sàn/tường/trần. Camera trên robot đọc marker → **pose estimation qua homography** (từ kích thước marker đã biết + hình ảnh → tính khoảng cách và góc).

- **Độ chính xác:** ±10-50 mm (phụ thuộc khoảng cách camera-marker)
- **Ưu điểm:** Rẻ (in marker + camera), encode được thông tin phong phú (vị trí, zone, hướng)
- **Nhược điểm:** Cần đủ sáng, marker bẩn/hư = mất localization tại điểm đó, **chỉ localize tại vị trí marker** (không liên tục giữa các marker)

#### Reflector-based (Laser Triangulation)

Robot gắn **đầu phát laser xoay 360°**. Tia laser chiếu vào **reflector** (băng/trụ phản quang) tại vị trí đã biết. Triangulation từ ≥3 reflector → pose.

- **Độ chính xác:** ±1-5 mm — **cao nhất** trong các phương pháp
- **Tần suất:** 30-40 Hz
- **Ưu điểm:** Cực chính xác, tin cậy, phù hợp ứng dụng yêu cầu <5mm
- **Nhược điểm:** Chi phí cao, reflector che khuất = mất localization, thay đổi layout = lắp lại

#### UWB (Ultra-Wideband) Beacons

Phát **xung radio cực ngắn** (nanosecond) trên phổ tần rộng. Đo khoảng cách bằng **Time of Arrival (ToA)** hoặc **Time Difference of Arrival (TDoA)**. Trilateration từ ≥3 anchor → vị trí.

- **Độ chính xác:** 10-30 cm (line-of-sight)
- **Tầm:** 1-50 m
- **Ưu điểm:** Ít bị multipath so với Wi-Fi, xuyên qua vật liệu nhẹ
- **Nhược điểm:** Cần lắp anchor, bị ảnh hưởng kim loại và bề mặt phản xạ

#### RFID

Tag passive gắn tại vị trí đã biết. Reader trên robot đọc tag khi đi qua → xác nhận vị trí.

- **Độ chính xác:** <5 mm (marker) đến vài mét (ranging)
- **Ưu điểm:** Tag rẻ, không cần pin, bền
- **Nhược điểm:** Chỉ localize khi ở gần tag, tầm đọc hạn chế

### 3.2 Natural navigation

Robot dùng **sensor tự có** (LiDAR, camera) để nhận biết môi trường, không cần hạ tầng bổ sung.

#### LiDAR SLAM

Robot dùng LiDAR quét môi trường → **scan matching** (đối sánh scan hiện tại với scan/bản đồ trước đó) để ước tính chuyển động, đồng thời cập nhật bản đồ.

| Thuật toán | Cơ chế | Điểm mạnh | Điểm yếu |
|------------|--------|-----------|----------|
| **GMapping** | Rao-Blackwellized Particle Filter | Phù hợp môi trường nhỏ-trung | Cần odometry tốt, tốn bộ nhớ khi map lớn |
| **Hector SLAM** | Gauss-Newton scan matching | Không cần odometry | Drift khi robot chạy nhanh |
| **Cartographer** | Submap + Pose graph optimization | Mạnh mẽ, ít phụ thuộc odometry, có loop closure | Phức tạp hơn, cần hiểu để tune |
| **SLAM Toolbox** | Graph-based, lifelong SLAM | Actively maintained, cập nhật map liên tục | — |

> **Phenikaa-X:** Team dùng Cartographer — thuật toán mạnh nhưng phức tạp nhất trong nhóm. Layer 3 sẽ giải thích chi tiết thuật toán.

#### Visual SLAM

Dùng camera trích xuất **visual features** → tracking qua frames → ước tính chuyển động + 3D map. ORB-SLAM2 là đại diện tiêu biểu, chạy 3 threads song song: Tracking, Local Mapping, Loop Closing.

- **Ưu điểm:** Giàu thông tin (màu sắc, nhận dạng đối tượng), có thể dùng camera rẻ
- **Nhược điểm:** Nhạy ánh sáng, gặp khó trong môi trường lặp lại (kệ hàng giống nhau), tính toán nặng hơn LiDAR SLAM

#### AMCL (Adaptive Monte Carlo Localization)

**Localization thuần** trên bản đồ đã có sẵn (không làm SLAM). Dùng **particle filter**:

```
Particle filter — ý tưởng trực quan:

  Bước 1: RẢI — tạo hàng trăm "hạt" (particle), mỗi hạt = 1 giả thuyết vị trí

  Bước 2: DI CHUYỂN — robot đi, tất cả hạt cũng di chuyển theo motion model

  Bước 3: CÂN — so sánh scan thực với scan dự đoán tại mỗi hạt
           → hạt khớp → trọng số CAO
           → hạt sai  → trọng số THẤP

  Bước 4: LỌC — loại hạt trọng số thấp, nhân bản hạt trọng số cao

  Lặp lại → hạt HỘI TỤ về vị trí thực

  "Adaptive" = tự điều chỉnh số hạt (KLD sampling):
    Robot chắc chắn vị trí → ÍT hạt (tiết kiệm)
    Robot bất định cao     → NHIỀU hạt (tìm kỹ hơn)
```

- **Ưu điểm:** Nhẹ tính toán, xử lý được multimodal (nhiều giả thuyết vị trí song song), mature
- **Nhược điểm:** Cần bản đồ trước, chất lượng phụ thuộc bản đồ, chỉ 2D

### 3.3 Hybrid approaches

Không phương pháp/sensor nào hoàn hảo. Kết hợp bù trừ điểm yếu lẫn nhau.

| Tổ hợp | Lý do kết hợp |
|--------|---------------|
| **LiDAR SLAM + IMU** | IMU (100-1000 Hz) bù khoảng trống giữa LiDAR scan (10-15 Hz), giữ ổn định khi scan matching khó |
| **LiDAR SLAM + IMU + Encoders** | Encoder cung cấp quãng đường, IMU cung cấp góc, LiDAR sửa drift → **đây là combo Phenikaa-X** |
| **SLAM + UWB** | UWB vị trí tuyệt đối → sửa drift tích lũy (giảm lỗi ~22-25%) |
| **SLAM + Floor markers** | Marker = ground truth tại điểm cố định, reset drift. SLAM = liên tục giữa marker |
| **LiDAR + Camera** | Camera cung cấp semantic info (nhận dạng đối tượng) mà LiDAR không có |

**Kỹ thuật fusion phổ biến:**

- **EKF (Extended Kalman Filter):** Kết hợp nhiều sensor bất đồng bộ, ước lượng pose tối ưu (least squares). Đây là "keo dán" sensor fusion — chi tiết ở Layer 2.
- **Pose Graph Optimization:** Tối ưu toàn bộ quỹ đạo dựa trên constraint từ nhiều sensor — Cartographer dùng phương pháp này.

> **Phenikaa-X:** Team đang dùng combo LiDAR + IMU + Encoders → Cartographer. Đây là hybrid approach tiêu chuẩn cho AMR indoor. Trên sàn epoxy, encoder kém tin cậy (wheel slip) nên Cartographer cần được tune để **tin LiDAR và IMU hơn encoder**.

---

## 4. Sensors trong AMR Localization

### 4.1 2D LiDAR — "Đôi mắt" chính của AMR

**Nguyên lý:** Phát tia laser, đo khoảng cách bằng một trong hai phương pháp:
- **Time-of-Flight (ToF):** Đo thời gian tia laser đi-về. Khoảng cách = (tốc độ ánh sáng × thời gian) / 2
- **Phase-shift:** Phát laser dạng sóng, đo lệch pha giữa sóng phát và phản hồi → suy ra khoảng cách

Đầu phát/thu xoay liên tục → quét theo mặt phẳng ngang → tạo **laser scan** — mảng giá trị (angle, distance).

```
      Laser scan — nhìn từ trên xuống:

               0°
               │
     315°──────┼──────45°         Mỗi tia = 1 phép đo (angle, distance)
              ╱│╲                 200-1000 tia/scan
            ╱  │  ╲               Tần suất: 10-15 scan/giây
          ╱    │    ╲
   270°──┤   ROBOT   ├──90°
          ╲    │    ╱
            ╲  │  ╱
              ╲│╱
     225°──────┼──────135°
               │
             180°
```

**Thông số tiêu biểu:**

| Thông số | Giá trị |
|----------|---------|
| Góc quét (FoV) | 200-270° |
| Phân giải góc | 0.33-1°/tia |
| Tầm đo | 0.05-25 m |
| Tần suất | 10-15 Hz |
| Số điểm/scan | 200-1000 |

**Vai trò trong localization:** LiDAR cung cấp input chính cho scan matching — "trái tim" của SLAM. So sánh hình dạng môi trường (tường, cột, kệ hàng) qua các scan liên tiếp để ước tính chuyển động.

**Hạn chế:** Chỉ quét 1 mặt phẳng ngang → không phát hiện vật cản thấp/cao hơn mặt phẳng quét. Không phân loại đối tượng (không biết đó là tường hay người).

### 4.2 IMU — "La bàn + Gia tốc kế" của robot

**Thành phần:**
- **Accelerometer:** Đo gia tốc tuyến tính 3 trục (aₓ, aᵧ, a_z)
- **Gyroscope:** Đo vận tốc góc 3 trục (ωₓ, ωᵧ, ω_z)
- Nhiều IMU thêm **magnetometer** (la bàn) → 9-DOF

**Bài toán drift — vì sao IMU không đủ dùng một mình:**

```
Gyroscope:  ∫ vận tốc góc → GÓC
            Mỗi bước tích phân cộng thêm sai số nhỏ
            → Vài phút: góc sai hoàn toàn

Accelerometer: ∫∫ gia tốc → vận tốc → VỊ TRÍ
               Tích phân 2 lần → drift CÒN TỆ HƠN
               → Vài giây: vị trí đã không đáng tin
```

**Giải pháp drift:** Kết hợp với sensor khác (LiDAR, encoder) qua EKF fusion — IMU drift liên tục được sửa bởi LiDAR scan matching.

**Tại sao vẫn cần IMU:**
- **Tần số cao** (100-1000 Hz) vs LiDAR (10-15 Hz) → duy trì ước tính chuyển động **giữa các scan LiDAR**
- **Phát hiện chuyển động đột ngột** mà LiDAR có thể miss (va chạm, rung)
- **Đo nghiêng** (roll, pitch) — quan trọng nếu sàn không hoàn toàn phẳng

> **Phenikaa-X:** IMU đặc biệt quan trọng vì sàn epoxy trơn → encoder hay bị slip → IMU là nguồn đo góc (theta) đáng tin hơn encoder trong ngắn hạn.

### 4.3 Wheel Encoders — Đếm vòng quay bánh xe

**Nguyên lý:** Encoder gắn trên trục bánh xe, đếm số xung (pulse) tỷ lệ với góc quay. Từ bán kính bánh và số xung → quãng đường.

**Differential drive (Phenikaa-X):** 2 bánh chủ động độc lập. So sánh quãng đường 2 bánh → góc quay → trajectory. Đây là **dead reckoning**.

```
  Differential drive — tính toán:

  Bánh trái đi: d_L        Bánh phải đi: d_R

  Quãng đường robot:  d = (d_L + d_R) / 2
  Góc quay robot:     Δθ = (d_R - d_L) / b
                       └─ b = khoảng cách giữa 2 bánh

  d_L = d_R  → đi thẳng
  d_L > d_R  → rẽ phải
  d_L < d_R  → rẽ trái
  d_L = -d_R → xoay tại chỗ
```

**Sai số tích lũy (unbounded drift):**

| Loại sai số | Nguyên nhân | Đặc biệt trên sàn epoxy |
|-------------|-------------|-------------------------|
| **Systematic** | Sai đường kính bánh, sai khoảng cách 2 bánh | Không đổi |
| **Non-systematic** | Trượt bánh (wheel slip), sàn gồ ghề, tải thay đổi | **Nghiêm trọng** — epoxy trơn → slip thường xuyên, đặc biệt khi xoay tại chỗ hoặc tăng/giảm tốc |

Sau khoảng 10m di chuyển, odometry encoder có thể đã **không đáng tin** — vị trí ước tính lệch so với thực tế.

**Vai trò:** Odometry là nguồn dữ liệu chuyển động **cơ bản nhất** — liên tục, sẵn có, tần số cao. Dùng làm **prediction step** (bước dự đoán) trong các thuật toán localization, sau đó LiDAR/IMU sửa sai.

> **Phenikaa-X:** Trên sàn epoxy, encoder odometry drift theta (góc) nhanh khi xoay. Trong Cartographer, nên tune giảm trust odometry (tăng noise parameter) và để scan matching + IMU đóng vai trò chính trong ước lượng chuyển động.

### 4.4 Camera (tham khảo)

| Loại | Nguyên lý | Ưu điểm | Hạn chế |
|------|-----------|---------|--------|
| **Monocular** | 1 camera, trích xuất features 2D | Rẻ, nhẹ | Không biết scale thực |
| **Stereo** | 2 camera, tính depth qua disparity | Scale thực, 3D metric | Đắt hơn, cần calibration |
| **RGB-D** | Structured light / ToF → depth trực tiếp | Depth chính xác, dễ dùng | Tầm ngắn <10m, nhạy ánh sáng |

Camera thường kết hợp với LiDAR hơn là dùng độc lập cho AMR warehouse. Phenikaa-X hiện không dùng camera cho localization.

### 4.5 Sensor stack tổng hợp

```
Phenikaa-X sensor stack:

  ┌────────────────────────────────────────────────────┐
  │                  Cartographer (SLAM)                │
  │                                                    │
  │   Scan matching ←── LiDAR scan (10-15 Hz)          │
  │        │               Nguồn chính: hình dạng      │
  │        │               môi trường                   │
  │        ▼                                           │
  │   Pose estimate ←── IMU (100-1000 Hz)              │
  │        │               Bổ trợ: góc xoay,           │
  │        │               chuyển động giữa scan        │
  │        ▼                                           │
  │   Correction ←──── Encoders (50-100 Hz)            │
  │                        Bổ trợ: quãng đường,        │
  │                        ít tin cậy trên sàn epoxy   │
  └────────────────────────────────────────────────────┘

  Mức độ tin cậy trên sàn epoxy:
    LiDAR  ████████████  Cao nhất (không bị ảnh hưởng bởi sàn)
    IMU    ████████░░░░  Tốt ngắn hạn, drift dài hạn
    Encoder ████░░░░░░░░  Kém nhất (wheel slip trên epoxy)
```

---

## 5. Biểu diễn bản đồ

Bản đồ lưu thông tin về môi trường. Có nhiều cách biểu diễn, mỗi cách phù hợp mục đích khác nhau.

### 5.1 Occupancy Grid Map — Tiêu chuẩn cho AMR 2D

Chia không gian thành **lưới ô vuông đều nhau** (thường 5 cm × 5 cm). Mỗi ô lưu **xác suất bị chiếm** (occupied):

```
  Occupancy Grid — ví dụ:

  ■ = occupied (tường, vật cản)    P ≈ 1.0
  □ = free (đi được)               P ≈ 0.0
  ░ = unknown (chưa quét)          P = 0.5

  ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■ ■
  ■ □ □ □ □ □ □ □ □ □ □ ■
  ■ □ □ □ ■ ■ □ □ □ □ □ ■   ← ■ bên trong = kệ hàng
  ■ □ □ □ ■ ■ □ □ □ □ □ ■
  ■ □ □ □ □ □ □ □ □ □ □ ■
  ■ □ □ □ □ □ □ □ □ □ □ ■
  ■ ■ ■ ░ ░ ■ ■ ■ ■ ■ ■ ■
              └── cửa mở, phía sau chưa quét
```

**Cách LiDAR tạo occupancy grid:**
1. Mỗi tia laser quét qua không gian
2. Ô tia đi qua không chạm vật → "free" (P giảm)
3. Ô tia dừng lại (phản hồi) → "occupied" (P tăng)
4. Qua nhiều scan từ nhiều vị trí → Bayesian update → xác suất hội tụ

**Resolution (độ phân giải):** 0.05m (5 cm/ô) là tiêu chuẩn indoor. Nhỏ hơn = chi tiết hơn nhưng tốn RAM hơn.

**Ưu điểm:** Đơn giản, trực quan, phù hợp path planning (A*, Dijkstra), phổ biến nhất cho 2D navigation.

### 5.2 Point Cloud Map

Lưu **mọi điểm đo** từ sensor dưới dạng tập tọa độ (x, y) hoặc (x, y, z). Không rời rạc hóa thành grid.

- **Ưu điểm:** Chi tiết, không cần định nghĩa trước kích thước/resolution
- **Nhược điểm:** Tốn bộ nhớ, không biểu diễn "không gian trống" (chỉ biết nơi có vật cản), không phù hợp làm input trực tiếp cho path planning

### 5.3 Feature / Landmark Map

Chỉ lưu **đặc trưng nổi bật**: góc tường, cột, cạnh thẳng, visual keypoints. Mỗi landmark có tọa độ và descriptor.

- **Ưu điểm:** Rất nhẹ bộ nhớ, relocalization nhanh
- **Nhược điểm:** Phụ thuộc khả năng nhận dạng landmark, không hữu ích cho path planning

### 5.4 Khi nào dùng gì

| Use case | Map type |
|----------|----------|
| **AMR 2D navigation, path planning** | **Occupancy Grid** ← tiêu chuẩn |
| 3D reconstruction, nhận dạng đối tượng | Point Cloud |
| SLAM nhẹ, relocalization nhanh | Feature/Landmark |
| Thực tế | Thường kết hợp: Occupancy Grid cho navigation + Features cho localization |

> **Phenikaa-X:** Cartographer output occupancy grid map — đây là format bản đồ chuẩn mà team đang dùng.

---

## 6. Coordinate Frames và Transforms

Phần này đặc biệt quan trọng — hiểu coordinate frames là nền tảng để hiểu cách các module localization kết nối với nhau.

### 6.1 Ba frame cơ bản

```
TF Tree (Transform Tree) — chuỗi hệ tọa độ chuẩn cho AMR:

  map ──→ odom ──→ base_link ──→ laser_link
   │                    │
   │                    ├──→ imu_link
   │                    │
   │                    ├──→ wheel_left
   │                    │
   │                    └──→ wheel_right
   │
   │  map→odom: do LOCALIZATION cung cấp (AMCL, SLAM)
   │            = "phần bù drift"
   │
   │  odom→base_link: do ODOMETRY cung cấp (encoder + IMU)
   │                   = ước tính chuyển động liên tục
   │
   │  base_link→sensors: CẤU HÌNH CỨNG (đo 1 lần)
   │                      = vị trí sensor trên robot
```

| Frame | Gắn ở đâu | Đặc tính | Cung cấp bởi |
|-------|-----------|---------|--------------|
| **base_link** | Thân robot (tâm xoay) | Di chuyển cùng robot. Sensor position tương đối với frame này | Cấu hình cứng |
| **odom** | Cố định thế giới | **Liên tục, mượt** (không nhảy bậc) nhưng **drift không giới hạn** | Odometry (encoder + IMU fusion) |
| **map** | Cố định thế giới | **Không drift** nhưng **có thể nhảy bậc** khi localization hiệu chỉnh | Localization (AMCL, SLAM) |

### 6.2 Tại sao tách odom và map — trade-off cốt lõi

```
Vấn đề: Cần 2 thứ trái ngược nhau cùng lúc

  ┌─────────────────────────────────────────────┐
  │  Motor controller cần:                      │
  │    → Chuyển động MƯỢT (không giật)          │
  │    → Cập nhật liên tục, không nhảy bậc      │
  │    → Dùng ODOM frame                        │
  ├─────────────────────────────────────────────┤
  │  Path planner cần:                          │
  │    → Vị trí CHÍNH XÁC trên bản đồ          │
  │    → Không drift theo thời gian             │
  │    → Dùng MAP frame                         │
  └─────────────────────────────────────────────┘

  Giải pháp: 2 frame riêng biệt, mỗi frame phục vụ 1 nhu cầu

  map → odom = "phần bù drift"
    Localization tính: robot THỰC SỰ ở đâu (map frame)
    Odometry nghĩ: robot ở đâu (odom frame)
    Chênh lệch = transform map→odom
```

**Ví dụ thực tế:** Robot đi 50m, encoder bị drift 30cm. Odom frame nghĩ robot ở (50.3, 0). LiDAR scan matching xác nhận robot thực sự ở (50.0, 0) trên bản đồ. Localization publish transform map→odom = (-0.3, 0) — "odom đang sai 30cm về phía x".

Motor controller vẫn đọc odom frame → chuyển động mượt. Path planner đọc map frame → biết vị trí chính xác.

### 6.3 Bài toán transform thực tế

LiDAR gắn ở vị trí (0.2, 0, 0.3) so với base_link. LiDAR đo vật cản ở 5m, góc 30°.

**Vật cản ở đâu trên bản đồ?** → Cần chuỗi transforms:

```
Tọa độ trong laser_link
       ↓  (static transform: vị trí LiDAR trên robot)
Tọa độ trong base_link
       ↓  (odometry: robot đã đi đến đâu)
Tọa độ trong odom
       ↓  (localization: sửa drift)
Tọa độ trong map
       = VỊ TRÍ VẬT CẢN TRÊN BẢN ĐỒ
```

> **Phenikaa-X:** Port Cartographer sang C# cần **tái tạo logic TF tree** — quản lý transform giữa các frame và xâu chuỗi chúng. Đây là module nền tảng, sai ở đây → sai toàn bộ pipeline.

---

## 7. Thách thức trong Warehouse/Manufacturing

### 7.1 Tổng quan

| Challenge | Cơ chế gây lỗi | Hệ quả | Giải pháp |
|-----------|----------------|--------|-----------|
| **Bề mặt phản xạ** (kính, kim loại) | Tia LiDAR bị specular reflection → đo sai hoặc mất tín hiệu | Phantom walls, lỗ trống trong map | Dán diffuse tape, lọc outlier, bổ sung camera |
| **Hành lang dài** ít đặc trưng | Mọi scan trông giống nhau → scan matching không phân biệt vị trí | Drift nhanh theo trục dọc | Fusion IMU+encoder, đặt marker/reflector, UWB |
| **Môi trường động** (pallet, người) | Sensor data không khớp bản đồ gốc | Localization bất ổn đến thất bại | Phân biệt static/dynamic, cập nhật map định kỳ |
| **Multi-robot** | Robot khác = "vật cản di động" trong scan | Ghost obstacles, deadlock | FMS điều phối, lọc robot khỏi localization data |
| **Sàn rung** (máy móc nặng) | IMU accelerometer đo rung = nhầm gia tốc robot | Odometry nhiễu | Low-pass filter, đệm chống rung, giảm trọng số IMU |
| **Sàn epoxy trơn** | Ma sát thấp → wheel slip khi xoay/tăng tốc | Encoder drift theta nhanh | Giảm trust odometry, tăng trust LiDAR + IMU |

### 7.2 Focus: Sàn epoxy + Differential drive

Đây là challenge **trực tiếp** của Phenikaa-X. Phân tích kỹ hơn:

```
Tình huống wheel slip trên sàn epoxy:

  1. XOAY TẠI CHỖ (in-place rotation)
     Bánh trái: quay ngược ←     → Bánh phải: quay xuôi

     Sàn epoxy trơn → cả 2 bánh trượt
     Encoder đếm: đã xoay 90°
     Thực tế: chỉ xoay 75°
     → SAI 15° ngay lập tức

  2. TĂNG TỐC ĐỘT NGỘT
     Motor tăng tốc nhanh → bánh chủ động trượt trên epoxy
     Encoder đếm: đi 1.0m
     Thực tế: chỉ đi 0.85m
     → SAI 15cm mỗi lần tăng tốc

  3. MANG TẢI NẶNG
     Tải đè → tăng ma sát → giảm slip (ngược lại)
     Nhưng khi đặt xuống → tải giảm → slip tăng đột ngột
     → SAI KHÔNG DỰ ĐOÁN ĐƯỢC
```

**Giải pháp trong Cartographer:** Điều chỉnh trọng số trong sensor fusion:
- Tăng `odometry_motion_model.noise` → Cartographer tin odometry ít hơn
- Đảm bảo IMU data quality → IMU trở thành nguồn chính cho góc theta
- LiDAR scan matching vẫn là nguồn chính cho vị trí x, y

---

## 8. Glossary

Thuật ngữ sắp xếp theo nhóm chức năng, không theo alphabet, để dễ hiểu theo luồng.

### Pose và Movement

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Pose** | (x, y, θ) — vị trí + hướng robot trên mặt phẳng 2D. Mọi thuật toán localization quy về ước lượng pose | Odometry, Transform |
| **Odometry** | Ước lượng pose bằng tích lũy thay đổi từ encoder/IMU. Liên tục, mượt, nhưng drift | Dead reckoning, Drift |
| **Dead reckoning** | Ước vị trí từ vị trí ban đầu + các bước di chuyển tích lũy. Tổng quát hơn odometry | Odometry, IMU |
| **Drift** | Sai số ước lượng pose tăng dần theo thời gian. Odometric drift (encoder slip) và IMU drift (tích phân noise). Lý do chính AMR cần localization đầy đủ | Loop closure, Sensor fusion |

### SLAM Core

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Scan matching** | Tìm transform (dịch chuyển + xoay) tốt nhất để khớp 2 laser scan. ICP (lặp tìm điểm gần nhất) hoặc Correlative (tìm kiếm brute-force). "Trái tim" của LiDAR SLAM | Point cloud, Submap |
| **Loop closure** | Nhận diện robot quay lại vị trí cũ → phân bổ lại sai số cho toàn bộ quỹ đạo. Cơ chế duy nhất sửa sai lùi lại (retroactively) | Pose graph, Drift |
| **Submap** | Bản đồ cục bộ từ chuỗi scan liên tiếp. Drift thấp trong phạm vi nhỏ. "Đóng băng" khi hoàn tất | Pose graph, Scan matching |
| **Pose graph** | Đồ thị: node = pose/submap, edge = constraint (odometry/loop closure). Back-end của SLAM hiện đại, tối ưu toàn bộ quỹ đạo | Loop closure, Optimization |

### Map và Sensor

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Occupancy grid** | Lưới ô vuông, mỗi ô = P(occupied). Cập nhật Bayesian. Format bản đồ tiêu chuẩn cho AMR 2D | Ray casting, Resolution |
| **Point cloud** | Tập hợp điểm (x,y) hoặc (x,y,z) từ sensor. Input chính cho scan matching | LiDAR, Feature extraction |
| **Ray casting** | Mô phỏng tia laser trên bản đồ → khoảng cách dự đoán. Nền tảng observation model trong MCL | Occupancy grid, MCL |
| **Feature extraction** | Trích xuất đặc trưng hình học (đường thẳng, góc, cung) từ raw scan. Giảm data, tăng ổn định | Point cloud, Scan matching |

### Thuật toán Localization

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Particle filter (MCL)** | Tập hạt = tập giả thuyết vị trí, cập nhật trọng số theo sensor data, resample. Nền tảng AMCL | Observation model, Global localization |
| **EKF** | Kalman Filter cho hệ phi tuyến. Prediction + Update. Biểu diễn bằng mean + covariance (Gaussian). "Keo dán" sensor fusion | Sensor fusion, Covariance |
| **Sensor fusion** | Kết hợp nhiều sensor → ước lượng tốt hơn đơn lẻ. Khai thác ưu/nhược bù nhau | EKF, Odometry, IMU |

### Coordinate Frames

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **TF tree** | Cây quản lý quan hệ tọa độ giữa các frame. Cho phép chuyển đổi tọa độ giữa bất kỳ 2 frame | Frame, Transform |
| **map frame** | Cố định thế giới, không drift, có thể nhảy bậc. Cung cấp bởi localization | Odom frame |
| **odom frame** | Cố định thế giới, liên tục mượt, drift không giới hạn. Cung cấp bởi odometry | Map frame |
| **base_link** | Gắn cứng thân robot (tâm xoay). Gốc để mô tả vị trí sensor | TF tree |

### Khái niệm Xác suất

| Thuật ngữ | Định nghĩa | Liên hệ |
|-----------|-----------|---------|
| **Covariance** | Ma trận biểu diễn độ bất định của ước lượng pose. Ellipse lớn = bất định cao. EKF dùng covariance để quyết định tin sensor nào hơn | EKF, Sensor fusion |
| **Convergence** | Thuật toán lặp tiến dần đến nghiệm tối ưu. Ảnh hưởng thời gian robot "biết mình ở đâu" | Pose graph, Particle filter |
| **Motion model** | P(xₜ \| xₜ₋₁, uₜ) — mô hình chuyển động + bất định. Bước prediction trong EKF/MCL | Odometry, Covariance |
| **Observation model** | P(zₜ \| xₜ, m) — "nếu robot ở đây, sensor sẽ đo gì?" Bước correction trong EKF/MCL | Ray casting, Scan matching |
| **Real-time constraint** | Xử lý scan trước khi scan mới đến (<100ms cho LiDAR 10Hz). Cartographer chia local/global SLAM để đảm bảo | Submap, Pose graph |
| **Global localization** | Tìm vị trí từ đầu khi không biết ở đâu. Tốn tính toán, cần nhiều particle | Tracking, Kidnapped robot |
| **Kidnapped robot** | Robot bị di chuyển đột ngột mà không biết. Test case khắt khe nhất — cần phát hiện + global relocalization | Global localization, MCL |

---

> **Đọc tiếp:** Layer 2 — [How SLAM Works: Algorithmic Building Blocks](slam-building-blocks.md) (scan matching, pose graph optimization, EKF, design rationale)
> **Liên quan:** Layer 4b — [Localization Resilience](localization-resilience.md) (kidnapped robot detection, recovery strategies — mở rộng từ §Kidnapped Robot ở trên)
