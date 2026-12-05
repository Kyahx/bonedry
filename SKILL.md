---
name: bonedry
description: Rig, constrain, animate, lint, preview, and export mechanical assemblies, robotics, organic skinned characters, and procedural foliage in milliseconds using BoneDry (pure-Rust Native + WASM headless kinematics engine). Use whenever a task involves rigging multi-part .glb assemblies from Forma or Hullyeah, closed-loop 4-bar/piston/gear kinematics, Jacobian/FABRIK IK, Geodesic Voxel skinning + CoR deformation, procedural locomotion/wind sway, swept collision linting, 8-frame PNG contact-sheet previews, or exporting animated .glb, MuJoCo .mjcf, ROS 2 .urdf (+ loss report), OpenUSD .usda (UsdPhysics/mjcPhysics/UsdSkel), UE5, Godot 4, or Unity rigs.
---

# BoneDry — Headless Rigging, Kinematics & Procedural Animation Engine

Pure-Rust (~1 MB native / ~830 KB WASM) headless rigging, kinematics, and procedural animation engine built as a direct sibling to **Forma** (3D CAD) and **Hullyeah** (mesh conditioning & convex decomposition).

- **Canonical Core:** Meters, right-handed **Z-up**, radians internally (degrees in `BoneDry-Pipe` DSL), MJCF-superset constraint graph (closed loops, gear ratios, hydraulic pistons, tendons, exact Blow & Binstock polyhedral inertia).
- **Zero-GPU Visual Verification:** 8-frame isometric contact-sheet `.png` with swept inter-part collisions highlighted in red.
- **0-Token-When-Clean Lint:** Deterministic `animsmith`-grade track hygiene (`QUAT_FLIP`, `LOOP_CLOSURE`, `LOOP_SEAM_VEL/ROT`, `HIGH_JERK_LDLJ`, `FOOT_SLIDE`, `SKIN_COLLAPSE`) + exact Rotational Conservative Advancement swept CCD.

## Rigid assembly goal planner

Use BoneDry directly for rig authoring. To deliver textured rigid motion across engines, provide BoneDry source in `motion` with the conditioned input bound as `assembly`. Request `animated` or `preview` through the gateway and check the receipt’s pose sample count. [Goal planner guide](https://github.com/wrong-nebula/forma/blob/main/examples/rigid-stack/README.md)

## Quick Setup (CLI & MCP)

```bash
# Native binary (build once, ~1 MB)
cargo build --release -p bonedry-cli

# Zero-dependency WASM CLI & MCP (Node >= 20, byte-for-byte identical to Native)
node npm/bin/bonedry.mjs eval -e '...' --out preview.png
node npm/bin/bonedry-mcp.mjs   # stdio MCP server: eval, inspect, tx, export
```

MCP server configuration (`mcp.json`):
```json
{
  "mcpServers": {
    "bonedry": {
      "command": "node",
      "args": ["/path/to/bonedry/npm/bin/bonedry-mcp.mjs"]
    }
  }
}
```

## Ecosystem Interop: Forma → Hullyeah → BoneDry

BoneDry shares Forma and Hullyeah's exact Z-up/glTF coordinate contract, `UCX_<part>_<idx>` / `*_LOD<n>` naming, Unix pipe flags (`--in -`, `--out -`, `-e`), and exit codes (`0` ok, `1` parse/eval error, `2` `--strict` lint failure, `3` I/O error).

1. **Forma → BoneDry (direct multi-part CAD rigging):**
   Export a multi-part scene from Forma (`scene=true`, `.glb`), then load and rig each named part in BoneDry:
   ```bash
   bonedry eval --in forma_gearbox.glb -e '
     rig = load() | rig_from_parts(root="base", name="gearbox", density=7850)
       | joint("j_drive", parent="base", child="drive_gear", type="hinge", anchor=(-0.030,0,0.048), axis=(0,0,1))
       | joint("j_pinion", parent="base", child="pinion_gear", type="hinge", anchor=(0.060,0,0.048), axis=(0,0,1))
       | joint("j_arm", parent="pinion_gear", child="output_arm", type="fixed")
       | gear_couple("mesh_2to1", master="j_drive", slave="j_pinion", ratio=-2.0)
     clip = rig | animate(name="spin", duration=2.0, fps=30, loop=true)
       | actuate("j_drive", from=0, to=360, continuous=true)
       | lint(swept_collision=true)
   ' --strict --out gearbox_8f.png --out gearbox.glb --out gearbox.mjcf --out gearbox.urdf --out gearbox.usda
   ```

2. **Forma → Hullyeah → BoneDry (conditioned PBR + `UCX_*` convex hulls + LODs):**
   When Hullyeah runs `decompose(per_part=true)` and `lod`, it embeds `UCX_<part>_<idx>` convex hulls and `<part>_LOD1/2` nodes into the `.glb`:
   ```bash
   forma eval -e '...' --scene --out - \
     | hullyeah --in - --out - --preset game \
     | bonedry eval --in - -e 'load() | rig_from_parts(root="base") | ...' --out - --format glb > rigged.glb
   ```
   BoneDry automatically:
   - Classifies `UCX_<part>_<idx>` into `Link::collision_hulls` and `<part>_LOD<n>` into `Link::lod_meshes` (no bogus links created).
   - Runs swept CCD directly against `UCX_*` convex hulls for fast, physics-accurate collision linting.
   - Preserves `UCX_*` hulls across `.glb`/`.ue.glb`/`.godot.glb`/`.unity.glb`, MuJoCo `.mjcf` (`contype="0"` visual + `<geom type="mesh">` hulls), ROS 2 `.urdf` (`<collision name="UCX_...">`), and OpenUSD `.usda` (`PhysicsMeshCollisionAPI` + `convexHull`).

## 5-Step Agent Workflow

1. **Discover DSL:** Run `bonedry spec` (or `bonedry spec --gbnf`) to see all operators.
2. **Build or Load Geometry:** Use `load("assembly.glb")` / `load()` (for `--in`), or built-in primitives (`part_box`, `part_cyl`, `part_gear`, `part_capsule`, `biped_rig`, `tree_rig`).
3. **Define Kinematics / Skinning:**
   - **Mechanical / Robotics:** `rig_from_parts(root=..., density=...) | joint(...) | loop_connect(...) | gear_couple(...) | piston(...) | tendon(...)`
   - **Organic / Foliage:** `biped_rig(...)`, `tree_rig(...)`, or `skeleton() | bone(...) | bind_skin(mesh=..., res=48, mode="cor") | bake_twist_bones(...)`
4. **Animate & Lint in One Turn:**
   Pipe into `animate(...) | actuate(...)` / `ik_track(...)` / `explode(...)` / `turntable(...)` / `walk_cycle(...)` / `wind_sway(...)` / `secondary_chain(...)` / `smooth(halflife=...)` / `lint(swept_collision=true)` and export both `preview.png` and target formats in the same `eval(out=[...])` call.
5. **Inspect Visually & Iterate with `tx`:**
   Read the 8-frame contact-sheet `.png` to verify motion, framing, and zero red collision highlights. Use `tx(op="checkpoint"|"undo"|"restore")` to explore variants in O(1) time.

## Supported Export Targets

| Extension | Addon | Notes |
|---|---|---|
| `.png` | `core.png_contact_sheet` | 8-frame software isometric contact sheet (red collision highlights) |
| `.glb` | `core.glb` | glTF 2.0 Y-up, rigid + `skins` + `UCX_*` hulls + hemisphere-aligned clips |
| `.mjcf` / `.xml` | `robotics.mjcf` | Lossless Z-up MuJoCo XML (closed loops, gear equalities, tendons, exact `diaginertia`) |
| `.urdf` | `robotics.urdf` | ROS 2 spanning-tree URDF + sibling `*.export_loss_report.json` |
| `.usda` / `.usd` | `usd.usda` | OpenUSD Z-up `UsdPhysics` + `mjcPhysics` + `UsdSkel` + `convexHull` UCX |
| `.ue.glb` | `ue.glb` | Unreal Engine 5 cm scale + `*.ue_retarget_map.json` (IK Rig / Mannequin) |
| `.godot.glb` | `godot.glb` | Godot 4 Y-up `SkeletonProfileHumanoid` + `-loop` clip naming |
| `.unity.glb` | `unity.glb` | Unity `HumanDescription` + `*.unity_avatar.json` |
