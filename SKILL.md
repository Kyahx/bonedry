---
name: bonedry
description: Rig, constrain, animate, simulate, train/roll out pure-Rust RL policies, lint, preview, and export 3D and 2D mechanical assemblies, robotics, organic skinned characters, ragdolls, vehicles, and procedural foliage in milliseconds using BoneDry (pure-Rust zero-GPU Native/WASM headless kinematics & RL engine). Use whenever a task involves 3D rigging (.glb from Forma/Hullyeah) OR 2D physics/IK/rigging/skinning (SVG vector import, 2D XPBD ragdolls/cars/4-bar linkages, 2-bone/FABRIK/multi-effector SDLS IK, Spine 4.2 .spine.json, Godot 4 .godot2d.tscn, Unity 2D .unity2d.json, transparent .spritesheet.png + .atlas.json, .anim.svg, .puffer2d.py), closed-loop kinematics, Geodesic Voxel/CoR skinning, procedural locomotion/wind sway, Bollo quintic policy_blend, PufferLib RL, swept collision linting, 8-frame .png or 12-frame .telemetry.png previews, or exporting .glb, .mjcf, .urdf, .usda, UE5, Godot 4, Unity, or Spine rigs.
---

# BoneDry — Headless Rigging, Kinematics & Procedural Animation Engine

Pure-Rust (`1.5 MB` native / `1.95 MB` WASM, `693 KB` gzipped) headless 3D + 2D rigging, kinematics, cloth, procedural animation, and PufferLib RL policy engine built as a direct sibling to **Forma** (3D CAD), **Hullyeah** (mesh conditioning & convex decomposition), **Jolteon** (rendering), and **RootCause** (environments).

- **Canonical Core:** 3D uses meters, right-handed **Z-up**; 2D uses meters, right-handed **Y-up** (`+X` right, `+Y` up, `+θ` CCW radians; optional `units("px", ppu=100)`), degrees in `BoneDry-Pipe` DSL, and polymorphic operator dispatch across 3D and 2D pipelines.
- **2D Physics, IK & Vector Rigging:** Enter 2D with `assembly_2d()`, `load_svg("art.svg")`, `skeleton_2d()`, `biped_2d()`, `quadruped_2d()`, `ragdoll_2d()`, `car_2d()`, or `plant_2d()`, then reuse `joint`, `loop_connect`, `gear_couple`, `bind_skin`, `cloth_cape`, `cloth_skirt`, `cloth_panel`, `animate`, `actuate`, `ik_track` (chain multiple for simultaneous multi-effector SDLS IK), `walk_cycle`, `cloth_sim`, `secondary_chain`, `simulate` (2D XPBD with `max_torque`, SAT/GJK/EPA & `EdgeChain` contacts), `smooth`, `avoid_collisions`, `lint`, and `extrude_3d` / `project_2d`.
- **3D & 2D XPBD Cloth Physics:** Attach garments to any 3D or 2D rig with `cloth_cape(...)`, `cloth_skirt(...)`, or `cloth_panel(...)` and simulate via `cloth_sim(wind=..., gust=..., substeps=8, collide_body=true)` (also auto-runs when finalizing a clip with attached cloth). Exports animated cloth natively to `.usda` (`points.timeSamples`), `.glb` (morph targets), `.spine.json` (`deform`), `.godot2d.tscn` (`polygon` tracks), and `.anim.svg`.
- **Zero-GPU Visual Verification:** 8-frame isometric contact-sheet `.png` (red swept-collision highlights) and 1920×1540 2×2-SSAA 12-frame + 4-trajectory RL `.telemetry.png`.
- **0-Token-When-Clean Lint & Active Collision Prevention:** Deterministic `animsmith`-grade track hygiene (`QUAT_FLIP`, `LOOP_CLOSURE`, `LOOP_SEAM_VEL/ROT`, `HIGH_JERK_LDLJ`, `FOOT_SLIDE`, `SKIN_COLLAPSE`) + exact Rotational Conservative Advancement swept CCD + active zero-allocation warm-started **GJK/EPA self-collision & penetration prevention** (`avoid_collisions(...)`, `ik_track(..., avoid_collisions=true)`, and unilateral XPBD rigid contacts at `0.23 μs/step` / `4.4M` queries/sec).
- **PufferLib Native C-ABI & Pure-Rust RL Rollouts:** Export any rig to `.puffer.py` backed by `libbonedry_puffer` (`3.9M` raw SPS bipedal balance + `1.0–1.2M` raw SPS generic arbitrary-rig C-ABI), train compact `~50–60 KB` `.bdpol.json` MLP policies, and run `policy_rollout(...)` or Bollo quintic `policy_blend(...)` natively in CLI, WASM, or the Forma Goal Planner with zero Python/PyTorch runtime.

## Cross-engine goal planner

Define a BoneDry product for a procedural rig, an imported Forma/Hullyeah assembly, or an RL policy rollout/blend. Request the clip, `.puffer.py` env, or preview through `achieve` and reference its output from any compatible consumer. [Goal planner guide](https://github.com/wrong-nebula/forma/blob/main/examples/goal-planner/README.md)

- **Binary contract:** Keep `target/release/bonedry` built in `<STACK_REPOS>/bonedry/target/release/bonedry` (or on `PATH`); the planner launches `bonedry mcp` with `cwd=<product_dir>` and calls `eval(code=..., strict=true, out=[...])` (or explicit `calls` with `eval`, `inspect`, `tx`, `export` accepting `out`, `paths`, or `path`).
- **Typed handoffs & named slots:** Reference upstream Forma (`kind: "cad"`) or Hullyeah (`kind: "conditioned"`) outputs via `load("${arm_cad}")` and external `.bdpol.json` policies via `policy_blend(policy="${arm_policy}", ...)`. Exported `.glb` preserves flat, uniquely named rigid link tracks and `UCX_*` collision hulls for `rigid-stack` & Jolteon.
- **Ready-to-run Goal Planner request:** See [`examples/forma_planner/goal_planner_request.json`](examples/forma_planner/goal_planner_request.json) (includes Forma 4-DOF arm → optional Hullyeah conditioning → BoneDry `policy_blend` + `.puffer.py` + `.mjcf` + `.usda` + `1920×1540` `.telemetry.png` with `png_size` check).

## Quick Setup (CLI & MCP)

Prefer the **native binary** (~3× faster cold start, ~16× less RAM than WASM, writes outputs directly to the local workspace):

```bash
# Option 1 (fastest): Prebuilt native binary from GitHub Releases
# Archives: bonedry-macos-arm64.tar.gz | bonedry-macos-x86_64.tar.gz | bonedry-linux-x86_64.tar.gz | bonedry-linux-arm64.tar.gz | bonedry-windows-x86_64.zip
curl -fsSL https://github.com/wrong-nebula/bonedry/releases/latest/download/bonedry-macos-arm64.tar.gz | tar -xz -C ~/.local/bin bonedry
bonedry --version

# Option 2: Build native binary from source (~1.5 MB)
cargo install --git https://github.com/wrong-nebula/bonedry.git --locked bonedry-cli
# Or from a local checkout:
cargo build --release -p bonedry-cli

# Option 3: Zero-dependency WASM CLI & MCP (Node >= 18, byte-for-byte identical to Native)
npx -y bonedry-3d eval -e '...' --out preview.png
# Or from a local checkout:
node npm/bin/bonedry.mjs eval -e '...' --out preview.png
node npm/bin/bonedry-mcp.mjs   # stdio MCP server: eval, inspect, tx, export
```

MCP server configuration (`mcp.json`, native binary preferred):
```json
{
  "mcpServers": {
    "bonedry": {
      "command": "bonedry",
      "args": ["mcp"]
    }
  }
}
```
*(If using the WASM fallback instead of the native binary, use `"command": "npx", "args": ["-y", "-p", "bonedry-3d", "bonedry-mcp"]` or `"command": "node", "args": ["/path/to/bonedry/npm/bin/bonedry-mcp.mjs"]`.)*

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

1. **Discover DSL:** Run `bonedry spec` (981-token core reference), `bonedry spec --2d` / `--gamedev` / `--robotics` / `--full` for focused domain specs, or `bonedry spec --gbnf` for the operator-exact constrained-decoding grammar. Use `--strict --deny-warnings` to enforce 0-error, 0-warning (`0-token-when-clean`) builds.
2. **Build or Load Geometry:** Use `load("assembly.glb")` / `load()` (for `--in`), or built-in primitives (`part_box`, `part_cyl`, `part_gear`, `part_capsule`, `biped_rig`, `tree_rig`).
3. **Define Kinematics / Skinning:**
   - **Mechanical / Robotics:** `rig_from_parts(root=..., density=...) | joint(...) | loop_connect(...) | gear_couple(...) | piston(...) | tendon(...)`
   - **Organic / Foliage:** `biped_rig(...)`, `tree_rig(...)`, or `skeleton() | bone(...) | bind_skin(mesh=..., res=48, mode="cor") | bake_twist_bones(...)`. Before a game-engine export (engines play back plain LBS), `refine_skin(gate=true)` smooths the weights and keeps the result only if fragility, ARAP and area distortion all drop and motion stays within ±5%. The outcome is reported under `skin_refine` in the eval output.
4. **Animate, Prevent Collisions & Lint in One Turn:**
   Pipe into `animate(...) | actuate(...)` / `ik_track(..., avoid_collisions=true)` / `explode(...)` / `turntable(...)` / `walk_cycle(...)` / `wind_sway(...)` / `policy_rollout("policy.bdpol.json", ...)` / `policy_blend("policy.bdpol.json", duration=4.0, blend=0.25, return_home=true)` / `transition(clip_a, clip_b, duration=0.25)` / `avoid_collisions(margin=0.004, mode="auto"|"solver"|"project", swept=true)` / `secondary_chain(...)` / `smooth(halflife=...)` / `lint(swept_collision=true)` and export both `preview.png` / `.telemetry.png` and target formats in the same `eval(out=[...])` call.
   - Tip: Use `loop_connect("name", a="l1", b="l2", at=(x,y,z))` with world pin coordinates for closed loops, and `actuate("j", from=0, to=360)` with `loop=true` (auto-enables `continuous=true`).
5. **Inspect Visually & Iterate with `tx`:**
   Read the 8-frame contact-sheet `.png` or 12-frame `.telemetry.png` to verify motion, framing, blend seams, and zero red collision highlights. For small parts, `bonedry eval --focus hand_L [--focus-radius 0.15] --out hand.png script.bd`, `export(rig, clip, out=["hand.png"], focus="hand_L")` or the MCP `eval`/`export` arguments `focus`/`focus_radius` frame every `.png` tile on that bone and its children. Use `tx(action="checkpoint"|"rollback"|"undo"|"reset")` to explore variants in O(1) time.

## PufferLib Generic Rig RL Workflow

```bash
# 1. Build CLI + native PufferLib C-ABI library (~409 KB)
cargo build --release -p bonedry-cli -p bonedry-puffer
# 2. Export self-contained .puffer.py (embeds compiled RigRlSpec JSON for ANY rig)
./target/release/bonedry eval --out arm.puffer.py examples/forma_planner/arm_rl.bd
# 3. Train compact ~51 KB .bdpol.json PPO policy at >1M raw C-ABI steps/sec
python3 rl/train_puffer_rig.py --env-py arm.puffer.py --out examples/policies/forma_arm_reach_ppo.bdpol.json
# 4. Roll out or Bollo-blend natively in Rust/WASM/Goal Planner (zero Python runtime)
./target/release/bonedry eval --strict --out arm.telemetry.png --out arm_rl.glb examples/forma_planner/arm_rl.bd
```

## Supported Export Targets

| Extension | Addon | Notes |
|---|---|---|
| `.png` | `core.png_contact_sheet` | 8-frame software isometric contact sheet (red collision highlights) |
| `.telemetry.png` | `core.telemetry_sheet` | 1920×1540 2×2-SSAA 12-frame + 4-trajectory RL sheet (balance & generic rigs) |
| `.puffer.py` | `bonedry-puffer` | Self-contained PufferLib / Gymnasium C-ABI vectorized RL env (embedded `RIG_SPEC_JSON`) |
| `.glb` | `core.glb` | glTF 2.0 Y-up, rigid + `skins` + `UCX_*` hulls + hemisphere-aligned clips; flat link nodes with `bonedry_parent` extras |
| `.nested.glb` | `core.glb` | Same as `.glb`, but link nodes nest along the joint tree (local rest TRS and tracks), as DCC and engine skeletons expect |
| `.mjcf` / `.xml` | `robotics.mjcf` | Lossless Z-up MuJoCo XML (closed loops, gear equalities, tendons, exact `diaginertia`) |
| `.urdf` | `robotics.urdf` | ROS 2 spanning-tree URDF + sibling `*.export_loss_report.json` |
| `.usda` / `.usd` | `usd.usda` | OpenUSD Z-up `UsdPhysics` + `mjcPhysics` + `UsdSkel` + `convexHull` UCX |
| `.ue.glb` | `ue.glb` | Unreal Engine 5 cm scale + `*.ue_retarget_map.json` (IK Rig / Mannequin) |
| `.godot.glb` | `godot.glb` | Godot 4 Y-up `SkeletonProfileHumanoid` + `-loop` clip naming |
| `.unity.glb` | `unity.glb` | Unity 3D `HumanDescription` + `*.unity_avatar.json` |
| `.spritesheet.png` | `core.spritesheet2d` | Transparent 2D sprite sheet + sibling `*.atlas.json` (Godot/Unity/Pixi/Phaser) |
| `.svg` / `.anim.svg` | `core.svg2d` | 2D vector contact sheet (`.svg`) or browser-playable SMIL `.anim.svg` (deforms `SkinnedMesh2D`) |
| `.spine.json` | `bonedry-spine` | Spine 4.2 JSON (bones, slots, weighted meshes, animated IK target bones, drawOrder) |
| `.godot2d.tscn` | `bonedry-godot` | Godot 4 2D `Skeleton2D` + weighted `Polygon2D` + `SkeletonModificationStack2D` + `AnimationPlayer` |
| `.unity2d.json` | `bonedry-unity` | Unity 2D Animation Package skeleton, weights & clip JSON |
| `.puffer2d.py` | `bonedry-puffer` | PufferLib 2D C-ABI (`bonedry_puffer_rig2d_*`) vectorized RL env |
| `.bd2d.json` | `core.bd2d_json` | Lossless canonical BoneDry 2D Rig + Clip JSON |

## Gamedev Character Packs, Combat Layering & Hot-Reload

- **Multi-clip bundles:** Author clips (`idle_breathe`, `walk_cycle`, `run_cycle`, `swing_attack`, `hit_react`, `mirror_clip`, `additive_layer`) and pack them via `pack_clips([primary, clip2, ...])` to export multi-animation `.glb`, `.spine.json`, `.godot2d.tscn`, and `.unity2d.json` in one call.
- **Gameplay metadata:** Attach `socket("weapon_R", parent="forearm_R", at=...)`, `root_motion("extract"|"in_place")`, `event("vfx_slash", at=0.28)`, `hitbox("slash", bone="forearm_R", from=0.18, to=0.35, radius=0.24, damage=30, kind="hitbox"|"hurtbox"|"iframe")`, and 2D `swap_slot("slot_head", at=0.16, attachment="battle_cry")`.
- **Interactive props & ropes:** `rope_3d`, `rope_2d` (`pin_end=true` for suspension bridges), `prop_chest`, `prop_chest_2d`, `prop_door`, `prop_sign`.
- **Weapons, traversal, state machines & retargeting:** `equip("greatsword"|"<custom_part>", socket="weapon_R")` + `two_hand_grip(arm="left")` + `look_at(target=...)`, `foot_lock()` + `polish_motion()`, `ragdoll_death(at=0.15, impulse=...)`, `pair_scene(clip_a, clip_b, sync_hitbox=true)`, `blink_cycle()` + `lip_sync("Hold the line!")` + `cloth_hair()`, `jump_arc`, `dodge_roll`, `crouch_walk`, `strafe_pack(eight_way=true)`, `quadruped_rig("wolf") | ... | quadruped_gait("gallop")`, `state_machine(entry="idle", transitions=[...])`, and `load_anim("mocap.glb")` + `dst_rig | retarget(clip, foot_lock=true)` (3D→3D or 3D→2D).
- **Skeleton anatomy:** `bone("upper_arm_L", ..., swing=95, twist=(-80, 80))` sets ball-joint limits when the bone is made, with the same keywords as `joint(type="ball")`. `mirror_bones(from="_L", to="_R")` copies each left bone, with its limits and contact excludes, to the other side. Side names follow Blender: `_L`, `.L`, `-L`, `L_` and `left`/`right` all work. `contact_exclude("hand_L", subtree=true)` turns off self-collision inside the hand. `equip("<custom_part>", bone="head", keep_world=true)` mounts a loaded part on a bone where it was modelled. `bake_twist_bones(limb=...)` also works after `animate(...)` and adds the twist tracks to the clip.
- **3D keyframe clips:** `rig | animate(name="walk", duration=1.6, fps=60, loop=true, speed=0.48) | keyframe(time=0.4, link="thigh_L", rot=(0, 10, 0), twist=0, offset=(0, 0, 0), ease="smoothstep")` (`bone=` is an alias of `link=`). 3D values are deltas from the rest pose, in the rest pose's world axes (`+X` forward, `+Y` left, `+Z` up; degrees and meters), not parent-local values like the 2D `keyframe(link=, at=, angle=)`. Keys resolve when the clip ends. An ease outside `linear`, `cubic`, `smoothstep`, `sine` is an `UNKNOWN_EASE` lint error (fails `--strict`). Inside the same clip:
  - `foot_lock(bone="foot_L", from=1.16, to=1.98, fade=0.12, pole=(0.6, 0, -0.1))` plants a foot over the window: heel-strike, foot-flat and ball-pivot roll with 2-bone leg IK. `pole` is the knee direction from the hip (world axes). `heel=` (heel behind the ankle) and `margin=` (reach kept below full leg extension) are meters; by default they are 0.035 m and 0.002 m scaled by leg length / 0.84 m. `animate(speed=)` makes locked feet glide back for in-place loops. Without `bone=`, `foot_lock(thresh=)` keeps its automatic behaviour on any clip.
  - `look_at(target=(x,y,z), weight=0.6, bone="head", axis=(0, 0, 1))` turns one bone so its local `axis` (default `+X`, as upstream) points at the target. Bones from `bone()` run along local `+Z`. Without `bone=`, the spine/chest/head chain look-at is unchanged.
  - `mirror_clip(from="_L", to="_R", shift=0.5)` copies one side's keys and foot locks onto the other side, mirrored and phase-shifted. Side names follow Blender (`thigh_L`, `thigh.L`, `L_thigh`, `thigh-l`, `leftThigh`). `mirror_clip()` and `mirror_clip(name=)` still make a full mirrored copy.
  - `rotation_constraint("c", source=, link=, ratio=, mode=)` couples keyed rotations (`q^r` = rotation `q` scaled to `r` of its angle), in script order, before joint limits. `mode="follow"` (default): `link` adds `ratio` of `source`'s keyed rotation to its own keys (finger tips, helper bones). `mode="share"`: `link` (usually the parent) takes `ratio` of `source`'s keyed rotation and `source` keeps the rest (shoulder rhythm). `mode="spread"` with `link=[...]`: the chain's total keyed rotation is spread evenly over its links (spine). It is a keyframe-solve rule, not a physics equality like `gear_couple`.
  - Keys clamped by ball-joint limits report `JOINT_LIMIT_VIOLATION` (warning above 1 deg, error above 15 deg).
- **Morph targets (blend shapes, shape keys):** `rig | morph_target("eyeBlink_L", mesh="face", at=(x,y,z), radius=0.015, delta=(dx,dy,dz), z_min=1.51, z_max=1.60, mirror=false)` sculpts one stroke into the named target on the rig's skinned meshes (`mesh=` picks one by name; default all). Vertices within `radius` move by `delta` with a smoothstep falloff; `z_min`/`z_max` keep vertices outside that height band still. Call it again with the same name to add more strokes. `mirror=true` also applies the stroke at the mirror point across `Y = 0` (`delta.y` negated) in the same target. Lengths follow `units()`.
  - `keyframe(time=0.4, morph="eyeBlink_L", weight=1.0, ease="smoothstep")` keys a target's weight in the clip, with the same eases and `UNKNOWN_EASE` check as bone keys. Morph keys can follow bone keys or a stage clip (`walk_cycle`, `idle_breathe`).
  - `blink_cycle()` and `lip_sync()` drive the targets named `blink`, `jaw_open` and `smile` when the rig has them. `shapes=[("blink", ["eyeBlink_L", "eyeBlink_R"]), ("jaw_open", "jawOpen")]` (channel, target or list of targets) names other targets. Where a key and a facial channel drive one target, the larger weight wins. A channel with no sculpted target keeps the stand-in `blink`/`jaw_open`/`smile` targets as before.
  - `.glb` writes glTF morph targets on every primitive, `mesh.weights`, `mesh.extras.targetNames` and one `weights` channel for each mesh. `.usda`/`.layered.usda`/`.ue.usda` do not write blend shapes yet: they add `<stem>.export_loss_report.json` naming the dropped targets.
- **Hot-reload into Godot/Unity/UE5:** `bonedry watch --strict --out Assets/hero.glb --out Assets/hero.png hero.bd`.
