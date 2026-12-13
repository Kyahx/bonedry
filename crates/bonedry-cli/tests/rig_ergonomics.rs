//! Skeleton ergonomics: bone `swing=`/`twist=`, `mirror_bones`, `contact_exclude(subtree=)`,
//! `equip(bone=, keep_world=)`, clip-stage `bake_twist_bones` and the opt-in `.nested.glb` hierarchy.

use bonedry_cli::BoneDryEngine;
use bonedry_core::{JointKind, RigGraph, Transform, Vec3};
use bonedry_export::{export_glb_bytes, export_glb_bytes_nested};
use serde_json::Value;

const ARM: &str = r#"
units("m")
rig = skeleton("arm_demo")
  | bone("hips", head=(0, 0, 0.9), tail=(0, 0, 1.1))
  | bone("upper_chest", parent="hips", head=(0, 0, 1.1), tail=(0, 0, 1.4))
  | bone("shoulder_L", parent="upper_chest", head=(0, 0.08, 1.4), tail=(0, 0.20, 1.4))
  | bone("upper_arm_L", parent="shoulder_L", head=(0, 0.20, 1.4), tail=(0, 0.42, 1.25), swing=95, twist=(-80, 80))
  | bone("forearm_L", parent="upper_arm_L", head=(0, 0.42, 1.25), tail=(0.05, 0.56, 1.0), twist=(-85, 85))
  | bone("hand_L", parent="forearm_L", head=(0.05, 0.56, 1.0), tail=(0.08, 0.62, 0.92))
  | bone("index_01_L", parent="hand_L", head=(0.09, 0.63, 0.88), tail=(0.11, 0.65, 0.84))
"#;

fn eval(script: &str) -> Result<BoneDryEngine, String> {
    let mut engine = BoneDryEngine::new();
    engine.eval_script(script, false, &[], None).map(|_| engine)
}

fn rig_of(engine: &BoneDryEngine) -> RigGraph {
    engine.store.current.rig.as_deref().expect("rig committed").clone()
}

fn joint_limits(rig: &RigGraph, bone: &str) -> (Option<f64>, Option<(f64, f64)>) {
    let id = rig.link_id(bone).unwrap();
    let j = rig.joints.iter().find(|j| j.child == id && !j.is_loop_closure).unwrap();
    let JointKind::Ball { swing_limit, twist_limit } = j.kind else {
        panic!("{bone}: expected a ball joint");
    };
    (
        swing_limit.map(f64::to_degrees),
        twist_limit.map(|(a, b)| (a.to_degrees(), b.to_degrees())),
    )
}

#[test]
fn dsl_mirror_limits_subtree_equip_and_clip_bake_twist_bones() {
    let script = format!(
        r#"
prop_asm = assembly() | part_box("prop", size=(0.04, 0.04, 0.04), at=(0.08, 0.62, 0.92))
{ARM}
  | contact_exclude("hand_L", subtree=true)
  | mirror_bones(from="_L", to="_R")
  | equip("prop", bone="hand_L", keep_world=true)

clip = rig | animate(name="twist_wave", duration=1.0, fps=10, loop=true)
  | actuate("j_forearm_L", from=-15, to=15, ease="smoothstep")
  | bake_twist_bones(limb="forearm_L", count=2)
  | bake_twist_bones(limb="forearm_R", count=2)
  | lint(swept_collision=false, foot_slide=false, skin_collapse=false, loop_closure=true)
"#
    );
    let mut engine = BoneDryEngine::new();
    let out = engine.eval_script(&script, false, &[], None).expect("rig ergonomics DSL failed");
    // 2 midline + 5 left + 5 right + 4 baked twist bones = 16 links
    assert_eq!(out.links, 16, "links={}", out.links);
}

#[test]
fn bone_swing_twist_match_ball_joint_keywords() {
    let rig = rig_of(&eval(ARM).unwrap());
    let (swing, twist) = joint_limits(&rig, "upper_arm_L");
    assert!((swing.unwrap() - 95.0).abs() < 1e-9);
    let t = twist.unwrap();
    assert!((t.0 + 80.0).abs() < 1e-9 && (t.1 - 80.0).abs() < 1e-9);
    let (swing, twist) = joint_limits(&rig, "forearm_L");
    assert!(swing.is_none() && (twist.unwrap().1 - 85.0).abs() < 1e-9);
    // No keyword, no limit: old scripts are unchanged.
    assert_eq!(joint_limits(&rig, "hand_L"), (None, None));

    // Same values as joint(type="ball", swing=, twist=) on an equivalent joint.
    let j = rig_of(
        &eval(
            r#"rig = skeleton("s") | bone("a", head=(0,0,0), tail=(0,0,1)) | bone("b", parent="a", head=(0,0,1), tail=(0,0,2))
  | joint("jb", parent="a", child="b", type="ball", anchor=(0,0,1), swing=95, twist=(-80, 80))"#,
        )
        .unwrap(),
    );
    let jb = j.joints.iter().find(|x| x.name == "jb").unwrap();
    let JointKind::Ball { swing_limit, twist_limit } = jb.kind else { panic!() };
    let up = rig.joints.iter().find(|x| x.name == "j_upper_arm_L").unwrap();
    let JointKind::Ball { swing_limit: s2, twist_limit: t2 } = up.kind else { panic!() };
    assert_eq!((swing_limit, twist_limit), (s2, t2));

    let err = eval(r#"rig = skeleton("s") | bone("root", head=(0,0,0), tail=(0,0,1), swing=30)"#).err().unwrap();
    assert!(err.contains("parent joint"), "{err}");
}

#[test]
fn mirror_bones_uses_blender_side_names() {
    let rig = rig_of(&eval(&format!("{ARM}  | mirror_bones(from=\"_L\", to=\"_R\")\n")).unwrap());
    assert_eq!(rig.links.len(), 12);
    let (h, t) = rig.bone_segment_world(rig.link_id("forearm_R").unwrap());
    assert!((h.y + 0.42).abs() < 1e-9 && (t.y + 0.56).abs() < 1e-9 && (t.x - 0.05).abs() < 1e-9);
    // Twist (lo, hi) -> (-hi, -lo); swing is kept.
    let (swing, twist) = joint_limits(&rig, "upper_arm_R");
    assert!((swing.unwrap() - 95.0).abs() < 1e-9);
    assert!((twist.unwrap().0 + 80.0).abs() < 1e-9);
    // Defaults are left -> right; any separator spelling of the side works.
    assert_eq!(rig_of(&eval(&format!("{ARM}  | mirror_bones()\n")).unwrap()).links.len(), 12);
    let blender = ARM.replace("_L\"", ".L\"");
    let rig = rig_of(&eval(&format!("{blender}  | mirror_bones(from=\".L\", to=\".R\")\n")).unwrap());
    assert!(rig.link_id("index_01.R").is_some());
    let rig = rig_of(&eval(&format!("{blender}  | mirror_bones(from=\"left\", to=\"right\")\n")).unwrap());
    assert_eq!(rig.links.len(), 12);

    let err = eval(&format!("{ARM}  | mirror_bones(from=\"_R\", to=\"_L\")\n")).err().unwrap();
    assert!(err.contains("no bone is on side '_R'"), "{err}");
    let err = eval(&format!("{ARM}  | mirror_bones(from=\"_L\", to=\".L\")\n")).err().unwrap();
    assert!(err.contains("opposite sides"), "{err}");
    let err = eval(&format!("{ARM}  | mirror_bones(from=\"_X\")\n")).err().unwrap();
    assert!(err.contains("is not a side"), "{err}");
}

#[test]
fn contact_exclude_subtree_excludes_every_pair_below_the_root() {
    let rig = rig_of(&eval(&format!("{ARM}  | contact_exclude(\"forearm_L\", subtree=true)\n")).unwrap());
    let id = |n: &str| rig.link_id(n).unwrap();
    assert!(rig.is_contact_excluded(id("forearm_L"), id("index_01_L")));
    assert!(rig.is_contact_excluded(id("hand_L"), id("index_01_L")));
    assert!(!rig.is_contact_excluded(id("upper_arm_L"), id("hand_L")));

    // The two-name form is unchanged.
    let rig = rig_of(&eval(&format!("{ARM}  | contact_exclude(\"hips\", \"hand_L\")\n")).unwrap());
    assert!(rig.is_contact_excluded(rig.link_id("hips").unwrap(), rig.link_id("hand_L").unwrap()));
    let err = eval(&format!("{ARM}  | contact_exclude(\"hips\")\n")).err().unwrap();
    assert!(err.contains("expects 2 link names"), "{err}");
    let err = eval(&format!("{ARM}  | contact_exclude(\"hips\", \"hand_L\", subtree=true)\n")).err().unwrap();
    assert!(err.contains("takes one link name"), "{err}");
}

#[test]
fn equip_on_bone_keeps_loaded_part_world_pose() {
    let script = format!(
        r#"
props = assembly() | part_box("lamp", size=(0.04, 0.02, 0.06), at=(0.08, 0.62, 0.92), rot=(0, 0, 30))
{ARM}
  | equip("lamp", bone="hand_L", keep_world=true)
"#
    );
    let rig = rig_of(&eval(&script).unwrap());
    assert!(rig.sockets.is_empty(), "bone= mounts without a socket");
    let prop = &rig.equipped_props[0];
    assert_eq!(rig.links[prop.parent.0].name, "hand_L");
    let mount = rig.links[prop.parent.0]
        .rest_world
        .compose(&Transform::from_pos_rot(prop.local_offset, prop.local_rot));
    let n = prop.mesh.positions.len() as f64;
    let centre = prop.mesh.positions.iter().fold(Vec3::ZERO, |a, &p| a + mount.transform_point(p)) * (1.0 / n);
    assert!((centre - Vec3::new(0.08, 0.62, 0.92)).length() < 1e-9, "centre {centre:?}");

    // keep_world=false: the part's local mesh sits at the bone head.
    let rig = rig_of(&eval(&script.replace("keep_world=true", "keep_world=false")).unwrap());
    let prop = &rig.equipped_props[0];
    let centre = prop.mesh.positions.iter().fold(Vec3::ZERO, |a, &p| a + p) * (1.0 / n);
    assert!(centre.length() < 1e-9);

    let err = eval(&script.replace("bone=\"hand_L\"", "bone=\"hand_L\", socket=\"s\"")).err().unwrap();
    assert!(err.contains("not both"), "{err}");
    let twice = script.replace(
        "props = assembly()",
        "other = assembly() | part_box(\"lamp\", size=(0.1, 0.1, 0.1))\nprops = assembly()",
    );
    let err = eval(&twice).err().unwrap();
    assert!(err.contains("2 loaded parts have this name"), "{err}");
    let err = eval(&format!("{ARM}  | equip(\"sword\", bone=\"hand_L\", keep_world=true)\n")).err().unwrap();
    assert!(err.contains("needs a part loaded"), "{err}");
    // Presets on a bone still work; the socket path is unchanged.
    let rig = rig_of(&eval(&format!("{ARM}  | equip(\"sword\", bone=\"hand_L\")\n")).unwrap());
    assert_eq!(rig.equipped_props[0].name, "sword");
    let rig = rig_of(&eval(&format!("{ARM}  | equip(\"sword\")\n")).unwrap());
    assert_eq!(rig.sockets[0].name, "weapon_R");
}

#[test]
fn bake_twist_bones_after_animate_adds_tracks() {
    let script = format!(
        r#"{ARM}
clip = rig | animate(name="twist", duration=1.0, fps=10, loop=true)
  | actuate("j_forearm_L", from=-30, to=30)
  | bake_twist_bones(limb="forearm_L", count=2)
"#
    );
    let engine = eval(&script).unwrap();
    let rig = rig_of(&engine);
    assert_eq!(rig.links.len(), 9);
    let clip = engine.store.current.clips.get("clip").expect("clip committed");
    let twist = rig.links.iter().find(|l| l.name.contains("twist")).expect("twist bone").id;
    let tr = clip.link_tracks.iter().find(|t| t.link_id == twist).expect("twist track");
    assert_eq!(tr.rotations.len(), clip.times.len());
}

fn glb_json(bytes: &[u8]) -> Value {
    let len = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
    serde_json::from_slice(&bytes[20..20 + len]).unwrap()
}

#[test]
fn glb_is_flat_by_default_and_nests_on_request() {
    let rig = rig_of(&eval(ARM).unwrap());
    let flat = glb_json(&export_glb_bytes(&rig, None).unwrap());
    let fnodes = flat["nodes"].as_array().unwrap();
    assert_eq!(fnodes[0]["children"].as_array().unwrap().len(), rig.links.len());
    let hand = fnodes.iter().find(|x| x["name"] == "hand_L").unwrap();
    assert_eq!(hand["extras"]["bonedry_parent"], "forearm_L");

    let g = glb_json(&export_glb_bytes_nested(&rig, None).unwrap());
    let nodes = g["nodes"].as_array().unwrap();
    let by_name = |n: &str| nodes.iter().position(|x| x["name"] == n).unwrap();
    let parent_of = |i: usize| {
        nodes.iter().position(|x| {
            x["children"].as_array().is_some_and(|c| c.iter().any(|v| v.as_u64() == Some(i as u64)))
        })
    };
    let hand = by_name("hand_L");
    assert_eq!(parent_of(hand), Some(by_name("forearm_L")));
    assert_eq!(nodes[hand]["extras"]["bonedry_parent"], "forearm_L");
    assert_eq!(parent_of(by_name("hips")), Some(0));
    // Local translation of hand_L = forearm length along the parent bone (+Z local -> +Y glTF).
    let t: Vec<f64> = nodes[hand]["translation"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    let len = (Vec3::new(0.05, 0.56, 1.0) - Vec3::new(0.0, 0.42, 1.25)).length();
    assert!((t[0].abs() + t[2].abs()) < 1e-5 && (t[1] - len).abs() < 1e-5, "{t:?}");

    // The `.nested.glb` suffix picks the nested form from `--out` / `export(out=[...])`.
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    engine.eval_script(ARM, false, &["arm.nested.glb".into(), "arm.glb".into()], None).unwrap();
    let outs: Vec<Value> = engine.captured_outputs.iter().map(|a| glb_json(&a.bytes)).collect();
    assert_eq!(outs[0]["nodes"], g["nodes"]);
    assert_eq!(outs[1]["nodes"], flat["nodes"]);
}
