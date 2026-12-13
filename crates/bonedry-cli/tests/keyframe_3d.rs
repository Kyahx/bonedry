//! 3D `keyframe()` and its clip-stage keywords: `foot_lock(bone=)`, `look_at(bone=)`,
//! `mirror_clip(from=, to=, shift=)`.

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Quat, Vec3};

const RIG: &str = r#"
units("m")
rig = skeleton("walker")
  | bone("hips", head=(0, 0, 0.92), tail=(0, 0, 1.06))
  | bone("spine", parent="hips", head=(0, 0, 1.06), tail=(0, 0, 1.30))
  | bone("head", parent="spine", head=(0, 0, 1.56), tail=(0, 0, 1.74))
  | bone("upper_arm_L", parent="spine", head=(0, 0.17, 1.42), tail=(0, 0.30, 1.16))
  | bone("upper_arm_R", parent="spine", head=(0, -0.17, 1.42), tail=(0, -0.30, 1.16))
  | bone("thigh_L", parent="hips", head=(0, 0.10, 0.92), tail=(0.02, 0.10, 0.50))
  | bone("shin_L", parent="thigh_L", head=(0.02, 0.10, 0.50), tail=(0, 0.10, 0.08))
  | bone("foot_L", parent="shin_L", head=(0, 0.10, 0.08), tail=(0.12, 0.10, 0.025))
  | bone("toe_L", parent="foot_L", head=(0.12, 0.10, 0.025), tail=(0.18, 0.10, 0.02))
  | bone("thigh_R", parent="hips", head=(0, -0.10, 0.92), tail=(0.02, -0.10, 0.50))
  | bone("shin_R", parent="thigh_R", head=(0.02, -0.10, 0.50), tail=(0, -0.10, 0.08))
  | bone("foot_R", parent="shin_R", head=(0, -0.10, 0.08), tail=(0.12, -0.10, 0.025))
  | bone("toe_R", parent="foot_R", head=(0.12, -0.10, 0.025), tail=(0.18, -0.10, 0.02))
"#;

fn eval(body: &str) -> Result<(BoneDryEngine, Clip), String> {
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    engine.eval_script(&format!("{RIG}{body}"), true, &[], None)?;
    let key = engine.store.current.active_clip.clone().ok_or("no active clip")?;
    let clip = (*engine.store.current.clips[&key]).clone();
    Ok((engine, clip))
}

fn track<'a>(clip: &'a Clip, bone: &str) -> &'a bonedry_core::LinkTrack {
    clip.link_tracks.iter().find(|t| t.link_name == bone).unwrap()
}

fn mirror_q(q: Quat) -> Quat {
    Quat::from_xyzw(-q.x, q.y, -q.z, q.w)
}

#[test]
fn keyframe_foot_lock_mirror_and_look_at_pipeline() {
    let (_, clip) = eval(
        r#"
walk = rig | animate(name="step", duration=0.8, fps=20, loop=true, speed=0.8)
  | keyframe(time=0.0, link="hips", offset=(0, 0, -0.02), rot=(0, 6, 0), ease="smoothstep")
  | keyframe(time=0.4, link="hips", offset=(0, 0, 0.02), rot=(0, 4, 0))
  | keyframe(time=0.0, bone="upper_arm_L", rot=(-20, 0, 0), twist=15)
  | keyframe(time=0.0, bone="thigh_L", rot=(0, -10, 0))
  | keyframe(time=0.4, bone="thigh_L", rot=(0, 15, 0), ease="cubic")
  | foot_lock(bone="foot_L", from=0.0, to=0.4, fade=0.05, pole=(1, 0, -0.2))
  | mirror_clip(from="_L", to="_R", shift=0.5)
  | look_at(target=(2, 0, 1.6), weight=0.5, bone="head", axis=(0, 0, 1))
  | rotation_constraint("arms", source="upper_arm_L", link="spine", ratio=0.2, mode="share")
  | lint(swept_collision=false, foot_slide=true, loop_closure=true)
"#,
    )
    .expect("keyframe pipeline");
    assert_eq!(clip.name, "step");
    assert_eq!(clip.num_frames(), 17);
    assert_eq!(clip.declared_speed_mps, Some(0.8));
    // Exact loop seam
    let hips = track(&clip, "hips");
    assert!((hips.positions[0] - hips.positions[16]).length() < 1e-12);
    // hips key at t=0 moves -0.02 in Z
    assert!((hips.positions[0].z - 0.90).abs() < 1e-9, "{:?}", hips.positions[0]);
}

#[test]
fn mirror_clip_side_copy_is_mirrored_and_phase_shifted() {
    let (_, clip) = eval(
        r#"
c = rig | animate(name="arms", duration=1.0, fps=10, loop=true)
  | keyframe(time=0.0, bone="upper_arm_L", rot=(-20, 10, 5), twist=12, ease="linear")
  | keyframe(time=0.3, bone="upper_arm_L", rot=(10, -15, 0), ease="linear")
  | mirror_clip(from="_L", to="_R", shift=0.5)
"#,
    )
    .unwrap();
    let l = track(&clip, "upper_arm_L");
    let r = track(&clip, "upper_arm_R");
    // R at frame f equals mirrored L at frame f - 5 (shift = 0.5 s); deltas mirror across XZ,
    // and both arms are mirror twins at rest, so world rotations mirror too.
    for f in 0..10 {
        let src = (f + 10 - 5) % 10;
        let want = mirror_q(l.rotations[src]);
        let ang = r.rotations[f].angle_between(want).to_degrees();
        assert!(ang < 1e-6, "frame {f}: {ang} deg");
    }
}

#[test]
fn look_at_bone_on_finished_clip_turns_only_that_bone() {
    let (_, base) = eval(r#"c = rig | animate(name="w", duration=1.0, fps=10, loop=true) | keyframe(time=0.0, bone="spine", rot=(0, 0, 10))"#).unwrap();
    let (engine, aimed) = eval(
        r#"
c = rig | animate(name="w", duration=1.0, fps=10, loop=true) | keyframe(time=0.0, bone="spine", rot=(0, 0, 10))
  | lint(foot_slide=false)
  | look_at(target=(1.0, 1.0, 1.7), bone="head", axis=(0, 0, 1))
"#,
    )
    .unwrap();
    let hb = track(&base, "head");
    let ha = track(&aimed, "head");
    let (h, t) = (ha.positions[3], ha.rotations[3]);
    let rig = engine.store.current.rig.clone().unwrap();
    let head = rig.link_id("head").unwrap();
    let (s0, s1) = rig.bone_segment_world(head);
    let shaft = t
        .rotate_vec3(rig.links[head.0].rest_world.rot.conjugate().rotate_vec3(s1 - s0))
        .normalize_or_zero();
    let to_t = (Vec3::new(1.0, 1.0, 1.7) - h).normalize_or_zero();
    assert!(shaft.dot(to_t) > 0.999, "head shaft not aimed: {}", shaft.dot(to_t));
    assert!(hb.rotations[3].angle_between(ha.rotations[3]) > 0.1);
    let sb = track(&base, "spine");
    let sa = track(&aimed, "spine");
    assert!(sb.rotations[3].angle_between(sa.rotations[3]) < 1e-3, "spine must not move");
}

#[test]
fn look_at_order_does_not_matter_inside_a_keyframe_clip() {
    let body = |order: &str| {
        format!(
            r#"c = rig | animate(name="w", duration=0.6, fps=10, loop=false)
  | keyframe(time=0.0, bone="thigh_L", rot=(0, -10, 0)) | keyframe(time=0.6, bone="thigh_L", rot=(0, 20, 0))
  {order}"#
        )
    };
    let lock = r#"| foot_lock(bone="foot_L", from=0.0, to=0.6)"#;
    let look = r#"| look_at(target=(1, 0, 1.6), bone="head", weight=0.5)"#;
    let (_, a) = eval(&body(&format!("{lock}\n  {look}"))).unwrap();
    let (_, b) = eval(&body(&format!("{look}\n  {lock}"))).unwrap();
    for (ta, tb) in a.link_tracks.iter().zip(&b.link_tracks) {
        for (qa, qb) in ta.rotations.iter().zip(&tb.rotations) {
            assert!(qa.angle_between(*qb) < 1e-12, "{}", ta.link_name);
        }
    }
}

#[test]
fn foot_lock_window_plants_the_foot() {
    let (_, clip) = eval(
        r#"
c = rig | animate(name="w", duration=1.0, fps=20, loop=false)
  | keyframe(time=0.0, link="hips", offset=(0, 0, 0))
  | keyframe(time=1.0, link="hips", offset=(0.2, 0, -0.05), ease="linear")
  | foot_lock(bone="foot_L", from=0.0, to=1.0)
"#,
    )
    .unwrap();
    // The ball (toe joint) stays planted while the heel may roll up
    let ball = track(&clip, "toe_L");
    for p in &ball.positions {
        let drift = (*p - ball.positions[0]).length();
        assert!(drift < 1e-3, "locked ball drifted {drift} m");
    }
    let free = track(&clip, "foot_R");
    assert!((free.positions[20].x - free.positions[0].x - 0.2).abs() < 1e-6);
}

#[test]
fn keyframe_3d_argument_errors() {
    let err = |body: &str| eval(body).err().unwrap_or_default();
    assert!(err(r#"c = rig | animate(name="w") | keyframe(time=0.0, link="spine", angle=10)"#).contains("is 2D"));
    assert!(err(r#"c = rig | animate(name="w") | keyframe(time=0.0, rot=(0, 0, 10))"#).contains("link="));
    assert!(err(r#"c = rig | animate(name="w") | keyframe(time=0.0, bone="spine")"#).contains("rot="));
    assert!(err(r#"c = rig | animate(name="w") | keyframe(time=0.0, bone="nope", rot=(0, 0, 1))"#).contains("unknown bone"));
    assert!(err(r#"c = rig | animate(name="w") | walk_cycle(stride=0.9, speed=1.2) | foot_lock(bone="foot_L", from=0, to=0.5)"#)
        .contains("foot_lock(thresh=)"));
    assert!(err(r#"c = rig | animate(name="w") | walk_cycle(stride=0.9, speed=1.2) | mirror_clip(from="_L", to="_R", shift=0.5)"#)
        .contains("mirror_clip(name=)"));
    assert!(err(r#"c = rig | animate(name="w") | foot_lock(bone="foot_L", speed=1.0)"#).contains("animate(..., speed=)"));
    assert!(err(r#"c = rig | animate(name="w") | mirror_clip(shift=0.5)"#).contains("needs from="));
    assert!(err(r#"c = rig | animate(name="w") | mirror_clip(from="_L", to="_L")"#).contains("opposite"));
    assert!(err(r#"c = rig | animate(name="w") | rotation_constraint("c", source="spine", link="head")"#).contains("ratio="));
    assert!(err(r#"c = rig | animate(name="w") | rotation_constraint("c", link=["spine"], mode="spread")"#).contains("two or more"));
    assert!(err(r#"c = rig | animate(name="w") | rotation_constraint("c", source="spine", link="head", ratio=1, mode="gear")"#).contains("expected"));
    assert!(err(r#"c = rig | animate(name="w") | walk_cycle(stride=0.9, speed=1.2) | rotation_constraint("c", source="spine", link="head", ratio=1)"#).contains("before the clip resolves"));
}

#[test]
fn upstream_forms_still_work_on_keyframe_clips() {
    // foot_lock(thresh=), look_at() without bone and mirror_clip(name=) finish the clip first
    let (_, c) = eval(
        r#"
c = rig | animate(name="w", duration=1.0, fps=10, loop=true)
  | keyframe(time=0.0, bone="spine", rot=(0, 0, 10))
  | foot_lock(thresh=0.05)
  | look_at(target=(1, 0, 1.6), weight=0.5)
  | mirror_clip(name="w_m")
"#,
    )
    .unwrap();
    assert_eq!(c.name, "w_m");
    assert_eq!(c.num_frames(), 11);
}

#[test]
fn keyframe_link_and_bone_alias_agree_and_unknown_ease_fails_strict() {
    let a = eval(r#"c = rig | animate(name="w", duration=0.5, fps=10) | keyframe(time=0.5, link="spine", rot=(0, 0, 20), offset=(0, 0, 0.01))"#).unwrap().1;
    let b = eval(r#"c = rig | animate(name="w", duration=0.5, fps=10) | keyframe(time=0.5, bone="spine", rot=(0, 0, 20), offset=(0, 0, 0.01))"#).unwrap().1;
    assert_eq!(track(&a, "spine").rotations, track(&b, "spine").rotations);
    assert_eq!(track(&a, "spine").positions, track(&b, "spine").positions);
    let e = eval(r#"c = rig | animate(name="w") | keyframe(time=0.5, link="spine", rot=(0, 0, 20), ease="smooth")"#)
        .err()
        .unwrap_or_default();
    assert!(e.contains("UNKNOWN_EASE"), "{e}");
    // Non-strict: reported, eased as smoothstep
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let out = engine
        .eval_script(&format!(r#"{RIG}c = rig | animate(name="w") | keyframe(time=0.5, link="spine", rot=(0, 0, 20), ease="smooth")"#), false, &[], None)
        .unwrap();
    assert!(out.lint.unwrap().issues.iter().any(|i| i.code == "UNKNOWN_EASE"));
}

#[test]
fn rotation_constraint_modes() {
    let base = r#"c = rig | animate(name="w", duration=1.0, fps=10, loop=false)
  | keyframe(time=0.0, link="spine", rot=(0, 0, 30)) | keyframe(time=0.0, link="upper_arm_L", rot=(40, 0, 0))"#;
    let (engine, plain) = eval(base).unwrap();
    let rig = engine.store.current.rig.clone().unwrap();
    let delta = |c: &Clip, b: &str| {
        let l = rig.link_id(b).unwrap();
        track(c, b).rotations[0].angle_between(rig.links[l.0].rest_world.rot).to_degrees()
    };
    // follow: head adds half the spine's keyed 30 deg on top of what it inherits
    let (_, f) = eval(&format!(r#"{base} | rotation_constraint("c", source="spine", link="head", ratio=0.5)"#)).unwrap();
    assert!((delta(&plain, "head") - 30.0).abs() < 1e-6 && (delta(&f, "head") - 45.0).abs() < 1e-6);
    // share: the spine (parent) takes 25% of the arm's 40 deg; the arm's world pose stays put
    let (_, s) = eval(&format!(r#"{base} | rotation_constraint("c", source="upper_arm_L", link="spine", ratio=0.25, mode="share")"#)).unwrap();
    assert!(delta(&s, "spine") > delta(&plain, "spine") + 1.0);
    assert!(track(&s, "upper_arm_L").rotations[0].angle_between(track(&plain, "upper_arm_L").rotations[0]) < 1e-3);
    // spread: hips+spine share the spine's 30 deg, 15 deg each
    let (_, sp) = eval(&format!(r#"{base} | rotation_constraint("c", link=["hips", "spine"], mode="spread")"#)).unwrap();
    assert!((delta(&sp, "hips") - 15.0).abs() < 1e-6 && (delta(&sp, "spine") - 30.0).abs() < 1e-6);
}

#[test]
fn mirror_clip_without_side_keywords_keeps_full_mirror() {
    let (_, c) = eval(r#"c = rig | animate(name="w", duration=1.0, fps=10) | keyframe(time=0.0, link="upper_arm_L", rot=(20, 0, 0)) | mirror_clip()"#).unwrap();
    assert_eq!(c.name, "w_mirrored");
}

#[test]
fn mirror_clip_side_copy_uses_blender_side_names() {
    let blender_rig = RIG.replace("_L\"", ".L\"").replace("_R\"", ".R\"");
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    engine
        .eval_script(
            &format!(r#"{blender_rig}c = rig | animate(name="w", duration=1.0, fps=10) | keyframe(time=0.0, link="upper_arm.L", rot=(20, 0, 0)) | mirror_clip(from=".L", to=".R")"#),
            true,
            &[],
            None,
        )
        .unwrap();
    let key = engine.store.current.active_clip.clone().unwrap();
    let c = engine.store.current.clips[&key].clone();
    let l = track(&c, "upper_arm.L").rotations[0];
    let r = track(&c, "upper_arm.R").rotations[0];
    assert!(r.angle_between(mirror_q(l)) < 1e-9);
}

#[test]
fn focus_export_option_frames_the_bone() {
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    engine
        .eval_script(
            &format!(r#"{RIG}c = rig | animate(name="w", duration=1.0, fps=10) | keyframe(time=0.0, link="spine", rot=(0, 0, 10))
export(rig, c, out=["full.png"])
export(rig, c, out=["foot.png"], focus="foot_L")"#),
            true,
            &[],
            None,
        )
        .unwrap();
    let arts = engine.take_captured_outputs();
    let png = |n: &str| arts.iter().find(|a| a.path.ends_with(n)).unwrap().bytes.clone();
    assert!(png("foot.png").starts_with(b"\x89PNG"));
    assert_ne!(png("foot.png"), png("full.png"));
    // Engine-level focus (CLI --focus, MCP focus=) applies to plain .png outputs
    engine.png_focus = Some(("foot_L".into(), None));
    engine.export_paths(&["foot2.png".into()], None).unwrap();
    let arts2 = engine.take_captured_outputs();
    assert_eq!(arts2[0].bytes, png("foot.png"));
}

#[test]
fn foot_lock_heel_and_margin_default_to_leg_scaled_values() {
    // Leg = thigh 0.42048 + shin 0.42048 m; defaults are 0.035 / 0.002 m scaled by leg / 0.84 m
    let leg = 2.0 * (0.02f64 * 0.02 + 0.42 * 0.42).sqrt();
    let k = leg / 0.84;
    let body = |extra: &str| {
        format!(
            r#"c = rig | animate(name="w", duration=1.0, fps=20, loop=true, speed=0.6)
  | keyframe(time=0.0, link="thigh_L", rot=(0, -20, 0)) | keyframe(time=0.5, link="thigh_L", rot=(0, 15, 0))
  | keyframe(time=0.0, link="foot_L", rot=(0, 10, 0)) | keyframe(time=0.5, link="foot_L", rot=(0, -15, 0))
  | foot_lock(bone="foot_L", from=0.0, to=0.5{extra})"#
        )
    };
    let (_, dflt) = eval(&body("")).unwrap();
    let (_, explicit) = eval(&body(&format!(", heel={}, margin={}", 0.035 * k, 0.002 * k))).unwrap();
    let (_, other) = eval(&body(", heel=0.08, margin=0.03")).unwrap();
    let mut max_diff = 0.0f64;
    for (a, b) in dflt.link_tracks.iter().zip(&explicit.link_tracks) {
        for (qa, qb) in a.rotations.iter().zip(&b.rotations) {
            assert!(qa.angle_between(*qb) < 1e-9, "{}", a.link_name);
        }
    }
    for (a, b) in dflt.link_tracks.iter().zip(&other.link_tracks) {
        for (qa, qb) in a.rotations.iter().zip(&b.rotations) {
            max_diff = max_diff.max(qa.angle_between(*qb));
        }
    }
    assert!(max_diff > 1e-3, "heel=/margin= must take effect");
    assert!(eval(&body(", heel=-1")).err().unwrap_or_default().contains("length >= 0"));
}
