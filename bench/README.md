# BoneDry Benchmark Suite

Reproducible, externally graded benchmarks measuring **BoneDry** (`Native` 1.0 MB & `WASM` 860 KB) against **Blender 5.3.0 (`bpy`)** and **Python (`trimesh + scipy + numpy`)** across:

1. **Deterministic System Performance, Memory, Footprint & Physical Accuracy** ([`run_perf.py`](run_perf.py) → [`results/perf_summary.json`](results/perf_summary.json))
2. **Blind Multi-Model LLM Ablation** (3 model tiers × 4 canonical rigging/kinematics tasks × 2 conditions = **24 isolated blind trials**, up to 3 turns each, independently re-executed and graded by [`grade_ablation.py`](grade_ablation.py) → [`results/llm_ablation.json`](results/llm_ablation.json))

![BoneDry Benchmarks](../assets/readme_benchmarks.png)

---

## Independent External Oracle (`bench/oracle.py`)

Every single artifact produced by BoneDry, Python, and Blender is graded symmetrically by [`oracle.py`](oracle.py) — a pure-Python verifier using only `numpy`, `scipy`, and `trimesh` (**zero BoneDry code imported**):

| Task | Description | Oracle Pass Criteria |
|---|---|---|
| **T1** | Closed-Loop 5-12-13 4-Bar Crank-Rocker | Static ground (`< 1 mm`), crank sweep `≥ 340°`, rocker oscillation `≥ 15°`, pin B & pin C closure `< 2 mm` on every frame, seamless loop |
| **T2** | Live Forma CAD 2:1 Gearbox + Exact URDF ([`forma_gearbox.glb`](fixtures/forma_gearbox.glb)) | Static base, drive sweep `≥ 345°`, counter-rotating gear ratio `-2.0` (`≤ 4°` error on all frames), pinion shaft drift `< 2 mm`, output arm rigid lock `< 2 mm`, URDF steel mass (`7850 kg/m³`) within `2%` of `trimesh` across all 4 parts |
| **T3** | 3-DOF Articulated Robot Arm IK | Static base, wrist `+X` tip visits all 3 3D waypoints within `2.5 cm`, elbow-wrist joint gap `< 5 mm`, seamless loop |
| **T4** | Collision-Free Swept Arm Actuation | Static post at `(0.20, 0.16, 0.14)`, arm sweep `≥ 45°`, **zero** collisions across all frames + 4× SLERP substeps via exact 3D Convex Hull Separating Axis Theorem (SAT) |
| **T5** | 16-Joint Skinned Biped Walk Cycle | Valid glTF 2.0 skin (`≥ 10` joints), finite `inverseBindMatrices`, normalized `WEIGHTS_0` (`∑w = 1`), joint motion `≥ 5 cm`, seamless loop |

> **Fairness Note on Quaternion Antipodal Flips:** Headless Blender 5.3.0's glTF 2.0 exporter re-canonicalizes quaternions to `w ≥ 0`, injecting antipodal flips at `±180°` crossings even when fed hemisphere-continuous inputs. Because glTF 2.0 allows antipodal quaternions under shortest-path SLERP, `oracle.py` reports `quat_flips` transparently without penalizing Blender's pass/fail score.

---

## 1. Deterministic Head-to-Head (`T2` Forma 2:1 Gearbox + URDF)

Measured cold-start from process spawn to exit on **macOS arm64** (Apple Silicon, Darwin 24.6.0, Python 3.13.1, Blender 5.3.0). Peak RSS is exact `maximum resident set size` from `/usr/bin/time -l`. All 4 engines pass [`oracle.py`](oracle.py) `T2`:

| Engine | Binary / Install | Cold-Start (median) | Peak Memory RSS | Script Tokens (`o200k_base`) | Quat Flips | Speedup vs Engine |
|---|---:|---:|---:|---:|---:|---:|
| **BoneDry Native (`--strict`)** | **1.02 MB** | **14.9 ms** | **3.5 MB** | **252** | **0** | **1.0×** |
| **BoneDry WASM (`node`)** | **860 KB** | **59.3 ms** | 57.2 MB | **252** | **0** | 4.0× slower |
| Python (`trimesh + scipy`) | ~180 MB | 575.3 ms | 96.8 MB | 1,552 | 0 | **38.7× slower** |
| Blender 5.3.0 headless (`bpy`) | 952.7 MB | 897.6 ms | 238.8 MB | 964 | 5 | **60.4× slower** |

### Full BoneDry Native Suite (`--strict` + External Oracle)

| Task | Cold-Start (median) | Peak RSS | Measured Oracle Accuracy |
|---|---:|---:|---|
| **T1** Closed-Loop 4-Bar (`examples/four_bar.bd`) | 13.7 ms | 2.5 MB | `17 µm` pin C closure, `359.88°` sweep, `48.58°` rocker amp |
| **T2** Forma CAD 2:1 Gearbox + URDF | 16.1 ms | 3.6 MB | `0.0°` gear ratio error, `1 µm` shaft drift, `0.0` mass rel err |
| **T3** 3-DOF SDLS IK Robot Arm | 14.9 ms | 2.7 MB | `[1.7, 8.6, 9.8] mm` waypoint errors, `0.0 m` loop seam |
| **T4** Rotational CA Swept CCD Arm | 10.3 ms | 2.4 MB | `60.0°` sweep, `0` collisions, `0.11 m` min clearance |
| **T5** 16-Joint Geodesic Voxel Biped Walk | 47.2 ms | 5.1 MB | `16` joints, normalized weights, `0.0 m` loop seam |

### Exact Polyhedral Inertia vs `trimesh` (Blow & Binstock 2004)

Across all 4 real beveled CAD parts in [`bench/fixtures/forma_gearbox.glb`](fixtures/forma_gearbox.glb) (`ρ = 7850 kg/m³`):

| Part | BoneDry Mass (kg) | `trimesh` Mass (kg) | Mass Rel. Error | Principal Inertia Rel. Error |
|---|---:|---:|---:|---:|
| `base` | 9.148519 | 9.148519 | `1.0e-8` | `6.0e-8` |
| `drive_gear` | 1.812904 | 1.812904 | `8.0e-8` | `6.0e-7` |
| `pinion_gear` | 0.401549 | 0.401549 | `1.14e-6` | `9.96e-6` |
| `output_arm` | 0.330574 | 0.330574 | `1.26e-6` | `4.09e-5` |

### Agent Context & Token Budgets (`o200k_base`)

| Artifact | Tokens (`o200k_base`) |
|---|---:|
| `bonedry mcp` `tools/list` JSON schema | **283** |
| `bonedry spec --gbnf` constrained decoding grammar | **337** |
| Full `bonedry spec` DSL reference | **907** |

---

## 2. Blind Multi-Model LLM Ablation (24 Isolated Trials)

Each model tier (`flash_lite`, `flash`, `pro`) solved `T1`–`T4` in complete isolation (forbidden from inspecting any repository source, examples, or tests) under two conditions:
- **Condition A (`Python / Blender`):** System `python3` (`numpy`, `scipy`, `trimesh`) or headless Blender 5.3.0 (`bpy`), up to 3 attempts with exact `oracle.py` failure feedback between turns.
- **Condition B (`BoneDry-Pipe`):** Given **only** the verbatim `907`-token `bonedry spec` output (zero pretraining exposure, zero examples), evaluated under `bonedry eval --strict`, up to 3 attempts.

Every saved script (`turn_1..turn_3`) was independently re-executed in a clean temp directory, graded by [`oracle.py`](oracle.py), timed, and token-counted with `tiktoken` (`o200k_base`).

### Summary by Model Tier

| Model Tier | Condition | Pass@1 | Pass@3 | Mean Turn-1 Tokens | Mean Cumulative Tokens | Mean Lines | Median Exec |
|---|---|---:|---:|---:|---:|---:|---:|
| **`flash_lite`** | Python / bpy | 0.0% (0/4) | **0.0% (0/4)** | 1,598 | 4,829 | 119.0 | 758.0 ms |
| **`flash_lite`** | **BoneDry-Pipe** | 0.0% (0/4) | **75.0% (3/4)** | **419** | **1,185** | **14.5** | **11.1 ms** |
| **`flash`** | Python / bpy | 75.0% (3/4) | 100.0% (4/4) | 3,684 | 4,515 | 320.5 | 541.1 ms |
| **`flash`** | **BoneDry-Pipe** | 50.0% (2/4) | 100.0% (4/4) | **404** | **825** | **14.8** | **9.6 ms** |
| **`pro`** | Python / bpy | 25.0% (1/4) | 100.0% (4/4) | 3,567 | 7,032 | 352.5 | 637.2 ms |
| **`pro`** | **BoneDry-Pipe** | 25.0% (1/4) | 75.0% (3/4) | **429** | **1,072** | **13.0** | **14.0 ms** |
| **OVERALL (n=12)** | Python / bpy | 33.3% (4/12) | 66.7% (8/12) | 2,949 | 5,458 | 264.0 | 697.2 ms |
| **OVERALL (n=12)** | **BoneDry-Pipe** | 25.0% (3/12) | **83.3% (10/12)** | **417 (7.1× fewer)** | **1,027 (5.3× fewer)** | **14.1 (18.7× less)** | **9.6 ms (72.5× faster)** |

### Key Takeaways & Honest Failure Analysis

1. **+75pp Small-Model Lift (`0% → 75%` on `flash_lite`):** Raw Python/Blender requires hand-writing glTF 2.0 binary accessors, Y-up↔Z-up conversions, off-origin shaft pivot matrices, 3-DOF IK, and dense collision checks (`119–540` lines). `flash_lite` failed all 4 tasks under Python/Blender (`0/4`), including hitting Blender 5.3.0's split-action glTF export trap on `T2` and colliding with the obstacle post on `T4`. Under BoneDry-Pipe's `14`-line DSL and deterministic `--strict` lint feedback, `flash_lite` solved `T2`, `T3`, and `T4` cleanly (`3/4`).
2. **5.3× Cumulative / 7.1× Turn-1 Token Reduction (`18.7×` Shorter Scripts):** Even when frontier models (`flash` / `pro`) pass both conditions, `Python / bpy` averages **3,567–6,187 tokens per turn** (up to **11,693 cumulative tokens** and **540 lines** on `T2`!), whereas BoneDry-Pipe solves the exact same CAD gearbox + URDF task in **11 lines / 235–254 turn-1 tokens** (`24.4×` fewer cumulative tokens on `pro T2`).
3. **Why `pro__T1__bonedry` missed `--strict` (Honest Finding):** Both BoneDry misses (`flash_lite T1`, `pro T1`) occurred because `--strict` enforces a **0.100 mm** closed-loop pin residual and `5 deg/s` loop seam gate — **20× tighter** than the external `2.0 mm` oracle. On turn 3, `pro__T1__bonedry` achieved a `0.136 mm` pin residual (15× better than the external oracle), yet `--strict` aborted GLB emission at `0.100 mm`. We report it unmodified as a failure under `--strict`.

---

## Reproducing Locally

```bash
# 1. Build release binary
cargo build --release -p bonedry-cli

# 2. Run deterministic head-to-head perf, inertia & token suite
python3 bench/run_perf.py

# 3. Re-render the 2400px retina benchmark chart from bench/results/*.json
python3 bench/render_benchmark_chart.py
```
