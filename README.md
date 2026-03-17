# Localization Knowledge Domain

> **Phiên bản:** 2026-03-17 | 6 knowledge files | Phenikaa-X context: Cartographer C#/.NET, differential drive, 2D LiDAR + IMU + Encoders, sàn epoxy.

## Knowledge Map

```
Layer 1                Layer 2                Layer 3
fundamentals.md  ───→  slam-building-blocks  ───→  slam-implementation
(Concepts)             (Algorithms)               (Config & Tuning)
                                                        │
                              ┌──────────────────────────┤
                              ▼                          ▼
                       Layer 4                    Layer 5
                       slam-runtime-pipeline      ceres-optimization
                       (System Runtime)           (Math & C# Port)
                              │
                              ▼
                       Layer 4b
                       localization-resilience
                       (Production Safety)
```

## Reading Paths

| Vai trò | Path | Thời gian |
|---------|------|-----------|
| **BA / Solution** | L1 → L2 (skim §1, §5, §6) → L4b | ~60 phút |
| **Software — Debug** | L1 → L2 → L3 → L4 → L4b | ~180 phút |
| **Software — C# Port** | L2 (§2 Scan Matching) → L5 → L3 §4 → L4 §5 (Threading + GC) | ~100 phút |
| **Quick Reference** | L3 §2 (Config) + L4 §7 (Param Dependencies) | ~30 phút |

## File Summary

| File | Layer | Nội dung | Dòng |
|------|-------|---------|------|
| [fundamentals.md](fundamentals.md) | 1 | Localization là gì, 3 phương pháp, sensors, map types, coordinate frames, warehouse challenges | ~636 |
| [slam-building-blocks.md](slam-building-blocks.md) | 2 | SLAM architecture, scan matching (ICP/Correlative/Ceres), pose graph optimization, EKF sensor fusion | ~788 |
| [slam-implementation.md](slam-implementation.md) | 3 | Cartographer config mapping, tuning methodology, C# port guide, SLAM Toolbox comparison, troubleshooting | ~706 |
| [slam-runtime-pipeline.md](slam-runtime-pipeline.md) | 4 | Sensor sync (OrderedMultiQueue), 10-step pipeline, submap lifecycle, pose extrapolator, threading, pure localization | ~786 |
| [localization-resilience.md](localization-resilience.md) | 4b | 5-state machine, confidence signals, kidnapped detection, recovery strategies, Phenikaa-X thresholds | ~644 |
| [ceres-optimization.md](ceres-optimization.md) | 5 | Cost function math, bicubic interpolation, auto-differentiation (Jet), Levenberg-Marquardt, FastCorrelative, C# AD strategy | ~721 |

## Phenikaa-X Context

| Aspect | Detail |
|--------|--------|
| **Localization engine** | Google Cartographer, ported to C#/.NET |
| **Hardware** | 2D LiDAR (10-15Hz) + IMU (100-200Hz) + Wheel Encoders (50Hz) |
| **Drive type** | Differential drive (2 independent wheels) |
| **Environment** | Sàn sơn epoxy (trơn → wheel slip cao) |
| **Operating mode** | Pure Localization (mapping chạy 1 lần, localize hàng ngày) |
| **Key challenge** | Team mò thông số trial-and-error vì chưa hiểu sâu thuật toán |
| **C# port risk** | Ceres auto-differentiation, GC pause, threading model |
