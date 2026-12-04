# BoneDry (`bonedry-3d`)

**A 1.0 MB native / 856 KB WASM pure-Rust headless rigging, kinematics & procedural animation engine built for AI agents, game engines, and robotics — CLI, WebAssembly, and 4-tool MCP server.**

<p align="center">
  <img src="assets/readme_hero.png" alt="BoneDry — Pure-Rust Headless Rigging, Kinematics & Procedural Animation Engine for AI Agents" width="100%" />
</p>

BoneDry replaces the ~1–2 GB **Blender + Rigify + Maya + PyBullet + custom URDF/glTF glue** stack with a single zero-GPU Rust/WASM binary—trading fragile GUI armatures, candy-wrapper LBS collapse, silent URDF closed-loop drops, and missed mid-frame collisions for a compact declarative pipe language (`BoneDry-Pipe`), an **MJCF-superset constraint graph** (closed-loop linkages, gears, pistons, tendons, exact Blow & Binstock inertia), Geodesic Voxel + Le & Hodgins CoR skinning, exact Rotational Conservative Advancement swept CCD, transactional O(1) CoW snapshots, and a built-in zero-GPU **8-frame contact-sheet PNG renderer**.

---

## Measured Head-to-Head (`macOS arm64`)

| Metric | Incumbent (`Blender.app` + Rigify / Python `PyBullet` + `trimesh`) | **BoneDry v0.1 (`--strict`)** | Delta |
|---|---:|---:|---:|
| **Binary / Install Footprint** | **953 MB – 2.1 GB** (DCC + Python/C++ wheels) | **1.0 MB** Native CLI/MCP · **856 KB** WASM | **~950× smaller** |
| **External Rust Crate Deps** | Python + C++ wheels / Qt / OpenGL | **3** (`serde`, `serde_json`, `miniz_oxide`) · **0 WASM imports** | Pure Rust |
| **Exact Polyhedral Inertia** | Manual CAD export / approximate boxes | **Blow & Binstock** signed-tet + 3×3 Jacobi (`< 1e-11` err, 300 fuzz) | Exact principal axes |
| **Closed-Loop 4-Bar / Gear Kinematics** | URDF silently drops loops; GUI-only in DCC | **Müller (2020) XPBD** (`1.6e-5 m` residual; exact gear phase lock) | Lossless MJCF + URDF report |
| **Swept Inter-Part Collision Lint** | Discrete frame sampling (misses tunneling) | **BVH + Rotational Conservative Advancement** (`100%` catch vs dense substep) | Red contact highlights |
| **Organic Deformation** | Raw LBS (candy-wrapper wrist/shoulder collapse) | **Geodesic Voxel Binding + Le & Hodgins CoR** + auto Swing–Twist baking | `0` volume collapse |
| **Procedural Walk & Foliage** | Foot-sliding keyframes / brittle rig controllers | **Overgrowth stride-wheel** (`0` travel-cancelled slide) + **RootCause wind sway** | `0-tok` clean loops |
| **MCP + Lint Token Overhead** | Verbose multi-turn error dumps | **4 tools (`eval`, `inspect`, `tx`, `export`)** · **0 extra tokens when clean** | Fused 1-turn `eval+out[]` |
| **Automated Verification** | — | **35 / 35 tests · 2,600+ fuzz oracle cases · 0 compiler warnings** | Native == WASM parity |

---

## Features

- **Declarative `BoneDry-Pipe` Language (`~500 tokens` + GBNF):** Chain assembly loading, rigid/skeletal binding, joints, closed loops, procedural motion, smoothing, and deterministic linting cleanly (`load() | rig_from_parts(...) | joint(...) | gear_couple(...) | animate(...) | actuate(...) | lint(...)`) with zero fragile GUI clicking.
- **Exact Mechanical & Robotics Kinematics:**
  - **Blow & Binstock** exact watertight polyhedral mass, center of mass, full 3×3 symmetric inertia tensor, and 3×3 Jacobi principal-axis diagonalization.
  - **Müller (2020) rigid-body XPBD** positional & angular constraint projections supporting `fixed`, `hinge` (limits + motor), `slider`, `ball` (swing/twist cone), hydraulic telescoping `piston`, `gear_couple`, spatial `tendon`, and **closed-loop 4-bar linkages** (`< 1.6e-5 m` residual).
  - **Analytic 2-Bone IK**, **Buss & Kim SDLS Jacobian IK** with exact SVD orthogonal null-space posture stacking (`P₁ = I - Σ vᵢvᵢᵀ`) and active-set box-limit clamping, and **FABRIK** multi-branch IK with swing-cone limits.

<p align="center">
  <img src="assets/readme_kinematics.png" alt="BoneDry Mechanical & Robotics Solvers: 4-Bar XPBD, SDLS 3-DOF Arm, Hydraulic Piston Boom" width="100%" />
</p>

- **Organic Skinning, CoR Deformation & Procedural Motion:**
  - **Geodesic Voxel Binding (GVB)** + **Le & Hodgins (2016) optimal Centers of Rotation (CoR)**, Dual-Quaternion Skinning (DQS), and automatic **Swing–Twist bone baking** (`bake_twist_bones`) to eliminate candy-wrapper collapse.
  - **Holden** exact closed-form critically damped springs on $\mathbb{R}^3$ & $\mathbb{SO}(3)$ (timestep-independent semigroup property verified across 500 fuzz tests), **Bollo quintic inertialization** (0 overshoot across 200 fuzz tests), **Overgrowth** surveyor-wheel stride-synced walk cycles, **Rain World** strict one-way secondary chains, and **RootCause** cantilever harmonic wind sway.

<p align="center">
  <img src="assets/readme_organic.png" alt="BoneDry Organic Skinning & Procedural Motion: GVB + CoR Biped Walk and RootCause Oak Wind Sway" width="100%" />
</p>

- **`animsmith`-Grade 0-Token-When-Clean Lint & Swept CCD:**
  - Deterministic track hygiene (`QUAT_FLIP`, `LOOP_CLOSURE`, curvature-calibrated `LOOP_SEAM_VEL` / `LOOP_SEAM_ROT`, Savitzky–Golay `LDLJ_JERK_SPIKE`), joint-limit checks, travel-cancelled `FOOT_SLIDE`, `SKIN_COLLAPSE`, and exact **Rotational Conservative Advancement** swept inter-part collision detection (automatically accelerated by Hullyeah `UCX_*` convex hulls when present).

<p align="center">
  <img src="assets/readme_lint_and_code.png" alt="BoneDry-Pipe Declarative DSL and Rotational Conservative Advancement Swept CCD Guard" width="100%" />
</p>

- **Zero-GPU 8-Frame Contact-Sheet PNG Renderer:** Software Z-buffered isometric contact sheet (`~25–55 KB` PNG) with depth silhouettes, skeletal bone overlays, green stance-foot indicators, and bright red swept-collision highlights.
- **Modular Core + 5 Engine/Simulation Addons:** Canonical Z-up MJCF-superset IR exports cleanly to glTF 2.0 (`.glb` with `skins` & `UCX_*`), **MuJoCo (`.mjcf`)**, **ROS 2 (`.urdf` + explicit `*.export_loss_report.json`)**, **OpenUSD (`.usda` `UsdPhysics` + `mjcPhysics` + `UsdSkel`)**, **Unreal Engine 5 (`.ue.glb` / `.ue.usda` cm + retarget map)**, **Godot 4 (`.godot.glb` + `.bonemap.tres`)**, and **Unity (`.unity.glb` + `.unity_avatar.json`)**.

---

## Quickstart

### Option 1 — Zero-Install via npm (Cross-Platform 856 KB WASM)

```bash
npx -y bonedry-3d eval --strict --out four_bar_8f.png --out four_bar.glb --out four_bar.mjcf --out four_bar.urdf examples/four_bar.bd
```

### Option 2 — Build Native Rust Binary (`1.0 MB`)

```bash
git clone https://github.com/wrong-nebula/bonedry.git
cd bonedry
cargo build --release -p bonedry-cli

./target/release/bonedry eval --strict \
  --out four_bar_8f.png --out four_bar.glb --out four_bar.mjcf --out four_bar.urdf --out four_bar.usda \
  examples/four_bar.bd
```

<p align="center">
  <img src="assets/readme_contact_sheet.png" alt="Built-In Pure-Rust 8-Frame Contact Sheet & Forma/Hullyeah Pipeline" width="100%" />
</p>

---

## Forma ↔ Hullyeah ↔ BoneDry Interoperability

BoneDry is built as a first-class sibling to [**Forma**](https://github.com/wrong-nebula/forma) (CAD/CSG) and [**Hullyeah**](https://github.com/wrong-nebula/hullyeah) (mesh conditioning, PBR ORM baking, `UCX_*` convex hulls & LODs). All three share canonical **meters, right-handed Z-up**, magic-byte `.glb` stdin/stdout streaming (`--in -`, `--out -`), `-e <code>`, `--json`, and aligned exit codes (`0` ok, `1` parse/eval error, `2` `--strict` lint failure, `3` I/O error).

```bash
# Single zero-temp-file Unix pipe: Forma CAD -> Hullyeah UCX/PBR -> BoneDry Rig/XPBD/Export
forma eval -e '...' --scene --out - \
  | hullyeah --in - --out - --preset game \
  | bonedry eval --strict --in - -e '
      rig = load() | rig_from_parts(root="base", name="gearbox", density=7850)
        | joint("j_drive", parent="base", child="drive_gear", type="hinge", anchor=(-0.030,0,0.048), axis=(0,0,1))
        | joint("j_pinion", parent="base", child="pinion_gear", type="hinge", anchor=(0.060,0,0.048), axis=(0,0,1))
        | joint("j_arm", parent="pinion_gear", child="output_arm", type="fixed")
        | gear_couple("mesh_2to1", master="j_drive", slave="j_pinion", ratio=-2.0)
      clip = rig | animate(name="spin", duration=2.0, fps=30, loop=true)
        | actuate("j_drive", from=0, to=360, continuous=true)
    ' --out - --format glb > gearbox_rigged.glb
```

| Interop Contract | Automatic Behavior in BoneDry |
|---|---|
| **`Forma` Multi-Part `.glb`** | Preserves every named CAD part (`base`, `drive_gear`, `pinion_gear`, `output_arm`), bakes non-unit scales, computes exact Blow & Binstock inertia, and animates in canonical Z-up meters. |
| **`Hullyeah` `UCX_<part>_<idx>` Hulls** | Classified automatically into `Link::collision_hulls` (transformed into the owning link's local frame; never turned into bogus links), used directly by **Rotational CA swept CCD**, and preserved across `.glb`/`.ue.glb` (`UCX_*` child nodes), `.mjcf` (`contype="0"` visual + convex mesh geoms), `.urdf` (`<collision name="UCX_...">`), and `.usda` (`PhysicsMeshCollisionAPI` + `convexHull`). |
| **`Hullyeah` `<part>_LOD1/2` Meshes** | Classified automatically into `Link::lod_meshes` in the owning link's local frame (reported in `bonedry inspect`). |
| **`RootCause` Botanical Foliage** | Native `tree_rig(...)` + periodic multi-harmonic cantilever `wind_sway(...)` aligned with biomechanical tree export contracts. |

---

## For AI Agents

BoneDry is designed for drop-in agent use via **MCP**, **CLI**, **Agent Skills**, **GBNF constrained decoding**, or the **zero-backend browser WASM playground**:

- **LLM Agent Skill:** [`SKILL.md`](SKILL.md)
- **Constrained-decoding grammar:** `bonedry spec --gbnf`
- **Language reference (~500 tokens):** `bonedry spec`
- **Zero-Backend Browser Playground:** [`web/index.html`](web/index.html) (loads `npm/wasm/bonedry.wasm` directly with drag-and-drop Forma/Hullyeah `.glb` VFS mounting)

### MCP Server Setup (`bonedry mcp` / `npx -y -p bonedry-3d bonedry-mcp`)

Add BoneDry's 4-tool stdio JSON-RPC 2.0 MCP server (`eval`, `inspect`, `tx`, `export` — fused 1-turn `eval(out=[...])`, O(1) CoW `tx` checkpoints/undo/rollback, automatic `load("*.glb")` virtual-FS mounting across Native & WASM) to Claude Code, Cursor, Codex, or Antigravity:

```json
{
  "mcpServers": {
    "bonedry": {
      "command": "npx",
      "args": ["-y", "-p", "bonedry-3d", "bonedry-mcp"]
    }
  }
}
```

Or invoke directly from any shell-capable agent:
```bash
bonedry spec                                                    # ~500-token BoneDry-Pipe reference
bonedry spec --gbnf                                             # GBNF grammar for constrained decoding
bonedry addons                                                  # List enabled core & addon exporters
bonedry eval --strict --out strip.png --out out.glb script.bd   # Fused rig + motion + lint + export
bonedry inspect --in forma.glb -e 'load() | rig_from_parts()'   # Exact Blow & Binstock inertia + UCX/LOD report
```

---

## npm Package (`bonedry-3d`)

Install or run BoneDry's zero-dependency WebAssembly engine directly from npm on macOS, Linux, Windows, or in JavaScript/TypeScript:

```bash
npm install bonedry-3d
npx -y bonedry-3d eval --strict --out walk_8f.png --out walk.glb examples/biped_walk.bd
npx -y -p bonedry-3d bonedry-mcp
```

```js
import { evalPipe } from "bonedry-3d";

const { result, artifacts } = await evalPipe(
  `rig = biped_rig("hero", res=32, mode="cor")
   clip = rig | animate(name="walk", duration=1.0, fps=30, loop=true) | walk_cycle()`,
  { strict: true, out: ["walk_8f.png", "walk.glb", "walk.usda"] }
);
```

---

## Core + Addons Architecture & Verification

<p align="center">
  <img src="assets/readme_pipeline.png" alt="Pure-Rust 3D Agent Stack: Forma to Hullyeah to BoneDry (~3.6 MB combined)" width="100%" />
</p>

| Layer | Crate | Role |
|---|---|---|
| **Core** | [`crates/bonedry-core`](crates/bonedry-core) | `f64` math + thin SVD, watertight `TriMesh`, MJCF-superset `RigGraph` + `SkinnedMesh` IR, O(1) CoW `TxStore`, `BoneDry-Pipe` DSL + GBNF, addon traits |
| **Core** | [`crates/bonedry-bind`](crates/bonedry-bind) | `bind_rigid` + Blow & Binstock exact polyhedral inertia & Jacobi diagonalization; Geodesic Voxel Binding (GVB), Le & Hodgins CoR / DQS / LBS, Swing–Twist baking |
| **Core** | [`crates/bonedry-solve`](crates/bonedry-solve) | Müller (2020) rigid-body XPBD (4-bar loops, pistons, gears, torque recovery), Analytic 2-Bone IK, Buss & Kim SDLS + exact SVD null-space stacking, FABRIK |
| **Core** | [`crates/bonedry-motion`](crates/bonedry-motion) | `explode`, `turntable`, `actuate`, `ik_track`, Holden exact $\mathbb{R}^3$/$\mathbb{SO}(3)$ springs, Bollo quintic inertialization, Overgrowth stride-wheel walk, Rain World secondary chains, `rootcause` wind sway |
| **Core** | [`crates/bonedry-lint`](crates/bonedry-lint) | 0-token-when-clean `animsmith` hygiene, Savitzky–Golay `LDLJ`, curvature-calibrated loop seams, BVH + Rotational Conservative Advancement swept CCD (`UCX_*`-accelerated), `FOOT_SLIDE` & `SKIN_COLLAPSE` |
| **Core** | [`crates/bonedry-render`](crates/bonedry-render) | Zero-GPU CPU Z-buffered 8-frame contact-sheet PNG renderer (silhouettes, bone overlays, red collision highlights, green stance indicators) |
| **Core** | [`crates/bonedry-export`](crates/bonedry-export) | glTF 2.0 `.glb` importer (`forma`/`hullyeah` `UCX_*` + `LOD*`) & exporter (`skins` + `UCX_*` + hemisphere continuity) + `AddonRegistry` |
| **Core** | [`crates/bonedry-cli`](crates/bonedry-cli) / [`crates/bonedry-wasm`](crates/bonedry-wasm) | Feature-gated native CLI + stdio MCP & zero-glue WASM `cdylib` (`npm/` `bonedry-3d` package) |
| **Addon** | [`addons/bonedry-robotics`](addons/bonedry-robotics) | MuJoCo `.mjcf`/`.xml` (`UCX_*` convex geoms), ROS 2 `.urdf` + `*.export_loss_report.json`, robotics inertia lint |
| **Addon** | [`addons/bonedry-usd`](addons/bonedry-usd) | OpenUSD `.usda` (`UsdPhysics` + `mjcPhysics` for Isaac Lab / Newton + `UsdSkel` + `convexHull` UCX) |
| **Addon** | [`addons/bonedry-ue`](addons/bonedry-ue) | Unreal Engine 5 `.ue.glb` & `.ue.usda` (cm `UsdSkel`), auto swing–twist baking, Mannequin retarget map |
| **Addon** | [`addons/bonedry-godot`](addons/bonedry-godot) | Godot 4 `.godot.glb` + native `SkeletonProfileHumanoid` `.bonemap.tres` |
| **Addon** | [`addons/bonedry-unity`](addons/bonedry-unity) | Unity `.unity.glb` + `.unity_avatar.json` (`HumanBodyBones` & root-motion metadata) |

Build a minimal core-only binary (excluding all engine/robotics addons) with `cargo build --release -p bonedry-cli --no-default-features`.

---

## Documentation, Examples & Sibling Ecosystem

- **Examples:** [`examples/four_bar.bd`](examples/four_bar.bd) · [`examples/ik_robot_arm.bd`](examples/ik_robot_arm.bd) · [`examples/biped_walk.bd`](examples/biped_walk.bd) · [`examples/rootcause_oak_wind.bd`](examples/rootcause_oak_wind.bd)
- **Architecture, DSL Spec & Addon Contracts:** [`docs/architecture.md`](docs/architecture.md)
- **Landscape, Pipelines, Formats & Architecture Research:** [`docs/research/headless_rigging_kinematics_deep_research.md`](docs/research/headless_rigging_kinematics_deep_research.md)
- **Implementation-Grade Algorithmic Deep Dive:** [`docs/research/kinematics_rigging_algorithms_deep_dive.md`](docs/research/kinematics_rigging_algorithms_deep_dive.md)

### Sibling Ecosystem (`wrong-nebula`)

- [**Forma**](https://github.com/wrong-nebula/forma) — `~1.7 MB` pure-Rust watertight polyhedral CAD/CSG engine (source `.glb` assemblies)
- [**Hullyeah**](https://github.com/wrong-nebula/hullyeah) — `~913 KB` pure-Rust mesh conditioner, PBR ORM baker, QEM LOD & `UCX_*` convex decomposition engine
- **HypBR** — physically calibrated procedural PBR materials
- **RootCause** — headless procedural nature engine (shared biomechanical `tree_rig` & `wind_sway` contracts)

## License

Dual-licensed under **MIT** or **Apache-2.0**.
