//! Sculpted `morph_target()`, `keyframe(morph=)` weight keys, `blink_cycle`/`lip_sync` driving
//! morph targets by name (`shapes=`), glTF morph export and the USD loss report.

use bonedry_cli::BoneDryEngine;
use bonedry_core::Clip;
use serde_json::Value;
use std::path::PathBuf;

const HERO: &str = r#"
units("m")
hero = biped_rig("morph_hero", res=24, mode="cor")
"#;

/// Strokes on the head of `biped_rig` (face at +X, eyes near z = 1.56).
const FACE: &str = r#"
  | morph_target("blink", at=(0.08, 0.03, 1.56), radius=0.08, delta=(0.0, 0.0, -0.02), mirror=true)
  | morph_target("smile", at=(0.08, 0.04, 1.48), radius=0.08, delta=(-0.01, 0.01, 0.02), mirror=true)
"#;

#[allow(dead_code)]
struct Run {
    engine: BoneDryEngine,
    clip: Option<Clip>,
}

impl std::fmt::Debug for Run {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Run")
    }
}

fn run(body: &str, strict: bool, outs: &[&str]) -> Result<Run, String> {
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let outs: Vec<PathBuf> = outs.iter().map(PathBuf::from).collect();
    engine.eval_script(&format!("{HERO}{body}"), strict, &outs, None)?;
    let clip = engine
        .store
        .current
        .active_clip
        .clone()
        .map(|k| (*engine.store.current.clips[&k]).clone());
    Ok(Run { engine, clip })
}

fn artifact<'a>(r: &'a Run, suffix: &str) -> Option<&'a [u8]> {
    r.engine
        .captured_outputs
        .iter()
        .find(|a| a.path.to_string_lossy().ends_with(suffix))
        .map(|a| a.bytes.as_slice())
}

fn glb_json(bytes: &[u8]) -> (Value, Vec<u8>) {
    let jlen = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
    let j: Value = serde_json::from_slice(&bytes[20..20 + jlen]).unwrap();
    let off = 20 + jlen;
    let blen = u32::from_le_bytes(bytes[off..off + 4].try_into().unwrap()) as usize;
    (j, bytes[off + 8..off + 8 + blen].to_vec())
}

fn f32s(j: &Value, bin: &[u8], acc: usize) -> Vec<f32> {
    let a = &j["accessors"][acc];
    let bv = &j["bufferViews"][a["bufferView"].as_u64().unwrap() as usize];
    let n = match a["type"].as_str().unwrap() {
        "SCALAR" => 1,
        "VEC3" => 3,
        "VEC4" => 4,
        _ => unreachable!(),
    } * a["count"].as_u64().unwrap() as usize;
    let start = bv["byteOffset"].as_u64().unwrap_or(0) as usize + a["byteOffset"].as_u64().unwrap_or(0) as usize;
    (0..n)
        .map(|i| f32::from_le_bytes(bin[start + 4 * i..start + 4 * i + 4].try_into().unwrap()))
        .collect()
}

/// `(targetNames, weights output per frame)` of the mesh node that has morph targets, for animation 0.
fn morph_export(bytes: &[u8]) -> (Vec<String>, Vec<Vec<f32>>) {
    let (j, bin) = glb_json(bytes);
    let (ni, mi) = j["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .find_map(|(ni, n)| {
            let mi = n["mesh"].as_u64()? as usize;
            j["meshes"][mi]["extras"]["targetNames"].as_array()?;
            Some((ni, mi))
        })
        .expect("a mesh with morph targets");
    let mesh = &j["meshes"][mi];
    let names: Vec<String> = mesh["extras"]["targetNames"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap().to_string())
        .collect();
    // glTF 2.0 3.7.2.2: every primitive has the same targets; POSITION has min/max; weights match
    for prim in mesh["primitives"].as_array().unwrap() {
        let t = prim["targets"].as_array().unwrap();
        assert_eq!(t.len(), names.len());
        for tgt in t {
            let a = &j["accessors"][tgt["POSITION"].as_u64().unwrap() as usize];
            assert!(a.get("min").is_some() && a.get("max").is_some());
        }
    }
    assert_eq!(mesh["weights"].as_array().unwrap().len(), names.len());
    let anim = &j["animations"][0];
    let chans: Vec<&Value> = anim["channels"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|c| c["target"]["path"] == "weights" && c["target"]["node"] == ni)
        .collect();
    assert_eq!(chans.len(), 1, "one weights channel per node and clip");
    let s = &anim["samplers"][chans[0]["sampler"].as_u64().unwrap() as usize];
    let times = f32s(&j, &bin, s["input"].as_u64().unwrap() as usize);
    let w = f32s(&j, &bin, s["output"].as_u64().unwrap() as usize);
    assert_eq!(w.len(), times.len() * names.len());
    let frames = w.chunks(names.len()).map(<[f32]>::to_vec).collect();
    (names, frames)
}

fn col(frames: &[Vec<f32>], names: &[String], name: &str) -> Vec<f32> {
    let i = names.iter().position(|n| n == name).unwrap_or_else(|| panic!("no target {name}"));
    frames.iter().map(|f| f[i]).collect()
}

#[test]
fn morph_target_strokes_and_morph_weight_keys() {
    // Port of the old `morph(name=)`/`morph_key(t=, target=)` test to the new words
    let r = run(
        &format!(
            r#"{FACE}
emote = hero | animate(duration=0.5, fps=10, loop=false, name="emote")
  | keyframe(time=0.0, morph="blink", weight=0.0)
  | keyframe(time=0.2, morph="blink", weight=1.0)
  | keyframe(time=0.4, morph="blink", weight=0.0)
  | keyframe(time=0.25, morph="smile", weight=0.8)
"#
        ),
        false,
        &["m.glb"],
    )
    .expect("morph eval");
    let rig = r.engine.store.current.rig.clone().unwrap();
    let mesh = &rig.skinned_meshes[0].mesh;
    assert_eq!(mesh.morph_targets.len(), 2);
    assert!(mesh.morph_targets[0].position_deltas.iter().any(|d| d.z < -0.01));
    let clip = r.clip.clone().unwrap();
    assert_eq!(clip.num_frames(), 6);
    assert_eq!(clip.morph_tracks.len(), 2);
    let blink = clip.morph_tracks.iter().find(|t| t.target_name == "blink").unwrap();
    assert!((blink.weights[2] - 1.0).abs() < 1e-6);
    assert!(blink.weights[1] > 0.0 && blink.weights[1] < 1.0);
    // A single key holds its weight over the whole clip
    let smile = clip.morph_tracks.iter().find(|t| t.target_name == "smile").unwrap();
    assert!(smile.weights.iter().all(|&w| (w - 0.8).abs() < 1e-6));

    let (names, frames) = morph_export(artifact(&r, "m.glb").unwrap());
    assert_eq!(names, ["blink", "smile"]);
    let b = col(&frames, &names, "blink");
    assert!((b[2] - 1.0).abs() < 1e-6 && b[0].abs() < 1e-6);
}

#[test]
fn morph_target_keywords_mesh_mirror_z_band_and_repeat() {
    let base = |strokes: &str| {
        run(strokes, false, &[]).map(|r| r.engine.store.current.rig.clone().unwrap())
    };
    let at = "at=(0.08, 0.03, 1.56), radius=0.08, delta=(0.0, 0.0, -0.02)";
    // Default: no mirror. The stroke at +Y leaves the mirror point at -Y still.
    let one = base(&format!("  | morph_target(\"m\", {at})\n")).unwrap();
    let mesh = &one.skinned_meshes[0].mesh;
    let d = &mesh.morph_targets[0].position_deltas;
    let moved_neg_y = mesh.positions.iter().zip(d).any(|(p, d)| p.y < -0.06 && d.length() > 1e-9);
    let moved_pos_y = mesh.positions.iter().zip(d).any(|(p, d)| p.y > 0.01 && d.length() > 1e-9);
    assert!(moved_pos_y && !moved_neg_y, "mirror must default to false");
    // mirror=true moves both sides
    let both = base(&format!("  | morph_target(\"m\", {at}, mirror=true)\n")).unwrap();
    let mesh_b = &both.skinned_meshes[0].mesh;
    let d_b = &mesh_b.morph_targets[0].position_deltas;
    assert!(mesh_b.positions.iter().zip(d_b).any(|(p, d)| p.y < -0.06 && d.length() > 1e-9));
    // Repeated calls add strokes to the same target
    let twice = base(&format!("  | morph_target(\"m\", {at})\n  | morph_target(\"m\", {at})\n")).unwrap();
    let d2 = &twice.skinned_meshes[0].mesh.morph_targets;
    assert_eq!(d2.len(), 1);
    for (a, b) in d.iter().zip(d2[0].position_deltas.iter()) {
        assert!((*a * 2.0 - *b).length() < 1e-12);
    }
    // z_min / z_max keep vertices outside the band still
    let band = base(&format!("  | morph_target(\"m\", {at}, z_min=1.55, z_max=1.57)\n")).unwrap();
    let mb = &band.skinned_meshes[0].mesh;
    for (p, d) in mb.positions.iter().zip(&mb.morph_targets[0].position_deltas) {
        if p.z < 1.55 || p.z > 1.57 {
            assert_eq!(d.length(), 0.0);
        }
    }
    assert!(mb.morph_targets[0].position_deltas.iter().any(|d| d.length() > 1e-9));
    // mesh= picks the skinned mesh by name; an unknown name is an error
    let sm_name = one.skinned_meshes[0].name.clone();
    let named = base(&format!("  | morph_target(\"m\", mesh=\"{sm_name}\", {at})\n")).unwrap();
    assert_eq!(named.skinned_meshes[0].mesh.morph_targets.len(), 1);
    let err = base(&format!("  | morph_target(\"m\", mesh=\"nope\", {at})\n")).unwrap_err();
    assert!(err.contains("no skinned mesh named 'nope'"), "{err}");
}

#[test]
fn keyframe_morph_errors_and_unknown_ease_is_strict_error() {
    let anim = |keys: &str, strict: bool| {
        run(
            &format!("{FACE}\nc = hero | animate(duration=0.4, fps=10, loop=false, name=\"c\")\n{keys}"),
            strict,
            &[],
        )
    };
    let e = anim("  | keyframe(time=0.1, morph=\"nope\", weight=1.0)\n", false).unwrap_err();
    assert!(e.contains("no morph_target(\"nope\")"), "{e}");
    let e = anim("  | keyframe(time=0.1, morph=\"blink\")\n", false).unwrap_err();
    assert!(e.contains("requires weight="), "{e}");
    let e = anim("  | keyframe(time=0.1, morph=\"blink\", weight=1, link=\"head\")\n", false).unwrap_err();
    assert!(e.contains("not link="), "{e}");
    let e = anim("  | keyframe(time=0.1, link=\"head\", weight=1)\n", false).unwrap_err();
    assert!(e.contains("needs morph="), "{e}");
    // The old house ease name is not in the vocabulary: lint reports it, --strict fails
    let r = anim("  | keyframe(time=0.1, morph=\"blink\", weight=1, ease=\"smooth\")\n", false).unwrap();
    assert_eq!(r.clip.unwrap().unknown_eases, vec!["smooth".to_string()]);
    let e = anim("  | keyframe(time=0.1, morph=\"blink\", weight=1, ease=\"smooth\")\n", true).unwrap_err();
    assert!(e.contains("UNKNOWN_EASE"), "{e}");
    assert!(anim("  | keyframe(time=0.1, morph=\"blink\", weight=1, ease=\"cubic\")\n", true).is_ok());
}

#[test]
fn morph_keys_ride_on_a_stage_clip_and_on_bone_keys() {
    // walk_cycle makes the clip; morph keys are added on top of it
    let r = run(
        &format!(
            "{FACE}\nc = hero | animate(duration=1.0, fps=10, name=\"w\") | walk_cycle(stride=0.8, speed=1.0)\n  | keyframe(time=0.0, morph=\"blink\", weight=0.0) | keyframe(time=0.5, morph=\"blink\", weight=1.0)\n"
        ),
        false,
        &[],
    )
    .unwrap();
    let clip = r.clip.unwrap();
    let pelvis = clip.link_tracks.iter().find(|t| t.link_name == "pelvis").unwrap();
    assert!(pelvis.positions.iter().any(|p| (*p - pelvis.positions[0]).length() > 1e-3), "walk kept");
    let blink = &clip.morph_tracks[0];
    assert_eq!(blink.weights.len(), clip.num_frames());
    assert!((blink.weights[5] - 1.0).abs() < 1e-6);
    // Looped clip: exact seam
    assert_eq!(blink.weights[0], *blink.weights.last().unwrap());
    // Bone keys and morph keys in one keyframe clip
    let r = run(
        &format!(
            "{FACE}\nc = hero | animate(duration=0.4, fps=10, loop=false, name=\"k\")\n  | keyframe(time=0.0, link=\"head\", rot=(0, 0, 0)) | keyframe(time=0.4, link=\"head\", rot=(0, 0, 20))\n  | keyframe(time=0.4, morph=\"smile\", weight=0.5)\n"
        ),
        false,
        &[],
    )
    .unwrap();
    let clip = r.clip.unwrap();
    assert_eq!(clip.morph_tracks.len(), 1);
    let head = clip.link_tracks.iter().find(|t| t.link_name == "head").unwrap();
    assert!(head.rotations[0].dot(*head.rotations.last().unwrap()).abs() < 0.9999);
}

#[test]
fn blink_cycle_without_sculpted_target_exports_upstream_stand_ins() {
    let r = run(
        "c = hero | animate(duration=1.0, fps=10, name=\"idle\") | idle_breathe() | blink_cycle(interval=0.5, duration=0.2)\n",
        false,
        &["a.glb"],
    )
    .unwrap();
    let (names, frames) = morph_export(artifact(&r, "a.glb").unwrap());
    assert_eq!(names, ["blink", "jaw_open", "smile"]);
    let fac = r.clip.clone().unwrap().facial.unwrap();
    let b = col(&frames, &names, "blink");
    assert_eq!(b, fac.blink_weights);
}

#[test]
fn blink_cycle_drives_a_sculpted_target_of_its_name() {
    let r = run(
        &format!(
            "{FACE}\nc = hero | animate(duration=1.0, fps=10, name=\"idle\") | idle_breathe() | blink_cycle(interval=0.5, duration=0.2)\n"
        ),
        false,
        &["a.glb"],
    )
    .unwrap();
    let (names, frames) = morph_export(artifact(&r, "a.glb").unwrap());
    // `blink` is sculpted; `jaw_open` and `smile` have no sculpted target... but `smile` is sculpted too
    assert_eq!(names, ["blink", "smile", "jaw_open"]);
    let fac = r.clip.clone().unwrap().facial.unwrap();
    assert!(fac.blink_weights.iter().any(|&w| w > 0.5));
    assert_eq!(col(&frames, &names, "blink"), fac.blink_weights);
    assert_eq!(col(&frames, &names, "jaw_open"), fac.jaw_open);
    assert_eq!(col(&frames, &names, "smile"), fac.mouth_smile);
}

#[test]
fn shapes_map_routes_blink_and_lip_sync_channels_by_name() {
    let rig = r#"
  | morph_target("eyeBlink_L", at=(0.08, 0.03, 1.56), radius=0.05, delta=(0, 0, -0.02))
  | morph_target("eyeBlink_R", at=(0.08, -0.03, 1.56), radius=0.05, delta=(0, 0, -0.02))
  | morph_target("jawOpen", at=(0.08, 0.0, 1.44), radius=0.06, delta=(0, 0, -0.02))
"#;
    let r = run(
        &format!(
            "{rig}\nc = hero | animate(duration=1.0, fps=10, name=\"talk\") | idle_breathe()\n  | keyframe(time=0.0, morph=\"eyeBlink_L\", weight=0.3)\n  | blink_cycle(interval=0.5, duration=0.2, shapes=[(\"blink\", [\"eyeBlink_L\", \"eyeBlink_R\"])])\n  | lip_sync(\"Hold on\", at=0.05, cps=12, shapes=[(\"jaw_open\", \"jawOpen\")])\n"
        ),
        false,
        &["a.glb"],
    )
    .unwrap();
    let (names, frames) = morph_export(artifact(&r, "a.glb").unwrap());
    // Blink and jaw go to the sculpted targets; only `smile` keeps upstream's stand-in
    assert_eq!(names, ["eyeBlink_L", "eyeBlink_R", "jawOpen", "smile"]);
    let clip = r.clip.clone().unwrap();
    let fac = clip.facial.as_ref().unwrap();
    assert_eq!(col(&frames, &names, "eyeBlink_R"), fac.blink_weights);
    // Keyed 0.3 and the blink channel: the larger weight wins
    let l = col(&frames, &names, "eyeBlink_L");
    for (fi, &w) in l.iter().enumerate() {
        assert!((w - fac.blink_weights[fi].max(0.3)).abs() < 1e-6);
    }
    assert_eq!(col(&frames, &names, "jawOpen"), fac.jaw_open);
    assert!(fac.jaw_open.iter().any(|&w| w > 0.1));
    assert_eq!(col(&frames, &names, "smile"), fac.mouth_smile);

    // Unknown channel or target names are errors
    let e = run(
        &format!("{rig}\nc = hero | animate(duration=1.0, fps=10) | idle_breathe() | blink_cycle(shapes=[(\"wink\", \"eyeBlink_L\")])\n"),
        false,
        &[],
    )
    .err()
    .unwrap();
    assert!(e.contains("unknown channel 'wink'"), "{e}");
    let e = run(
        &format!("{rig}\nc = hero | animate(duration=1.0, fps=10) | idle_breathe() | blink_cycle(shapes=[(\"blink\", \"eyeBlinkLeft\")])\n"),
        false,
        &[],
    )
    .err()
    .unwrap();
    assert!(e.contains("no morph_target(\"eyeBlinkLeft\")"), "{e}");
}

#[test]
fn usd_export_reports_blend_shapes_it_cannot_write() {
    let r = run(
        &format!("{FACE}\nc = hero | animate(duration=0.4, fps=10, name=\"c\") | keyframe(time=0, morph=\"blink\", weight=1)\n"),
        false,
        &["face.usda", "face.layered.usda"],
    )
    .unwrap();
    let rep: Value = serde_json::from_slice(artifact(&r, "face.export_loss_report.json").unwrap()).unwrap();
    assert_eq!(rep["lossless"], false);
    let names: Vec<&str> = rep["dropped_features"]
        .as_array()
        .unwrap()
        .iter()
        .map(|e| {
            assert_eq!(e["kind"], "blend_shape");
            e["name"].as_str().unwrap()
        })
        .collect();
    assert_eq!(names, vec!["blink", "smile"]);
    assert!(artifact(&r, "face.layered.export_loss_report.json").is_some());
    // Silent when clean: no sculpted targets, no report
    let clean = run("c = hero | animate(duration=0.4, fps=10, name=\"c\") | idle_breathe() | blink_cycle()\n", false, &["x.usda"]).unwrap();
    assert!(artifact(&clean, "x.usda").is_some());
    assert!(artifact(&clean, "export_loss_report.json").is_none());
}

#[test]
fn contact_sheet_shows_morph_weights() {
    let r = run(
        &format!("{FACE}\nc = hero | animate(duration=0.4, fps=10, loop=false, name=\"c\") | keyframe(time=0, morph=\"blink\", weight=0) | keyframe(time=0.4, morph=\"blink\", weight=1)\n"),
        false,
        &["s.png"],
    )
    .unwrap();
    let rig = r.engine.store.current.rig.clone().unwrap();
    let clip = r.clip.clone().unwrap();
    let w0 = clip.sample_morph_weights(&rig.skinned_meshes[0].mesh, 0.0);
    let w1 = clip.sample_morph_weights(&rig.skinned_meshes[0].mesh, 0.4);
    let wm = clip.sample_morph_weights(&rig.skinned_meshes[0].mesh, 0.25);
    assert_eq!(w0, vec![0.0, 0.0]);
    assert!((w1[0] - 1.0).abs() < 1e-6);
    assert!(wm[0] > 0.0 && wm[0] < 1.0);
    assert!(artifact(&r, "s.png").is_some());
}
