# ADR-0003 — Quasi-static gait and simulation-first development

Status: Accepted concept; verification pending. Recorded 2026-12-13. SYS-07, SYS-10–11, SYS-14.

Use wave gait with one robotic foot in swing; nominal signed static margin >= 0.10 m about combined CoM using verified robotic contacts only. Avoid crediting biological support. A capture-point diagnostic may supplement geometry but does not guarantee dynamic recovery. Faster tripod/tetrapod gaits and learned control are deferred until baseline evidence exists.

Use CPU-first MuJoCo, Python, NumPy/SciPy and headless tests; progress from rigid payload to passive dummy, then musculoskeletal models. Separate controller observations from simulator ground truth. CAD and physical tests follow mechanical evidence; independent simulator and physical calibration later. No human testing.

Evidence: [status](../status.md) reports baseline standing and sampled kinematic/static feasibility; actual repeated gait remains open. See [M1 protocol](../verification-m1.md). Retain failed scenarios and explicit limitations.
