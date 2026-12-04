use bonedry_bind::{bake_twist_bones, TwistBakeSpec};
use bonedry_core::{
    AddonManifest, BoneDryAddon, ExportArtifact, ExportContext, ExporterAddon, LintIssue,
    LintReport, LintSeverity, RigGraph, RigProfileAddon,
};
use bonedry_export::export_glb_bytes;
use std::collections::BTreeMap;
use std::fmt::Write;
use std::path::{Path, PathBuf};

/// Map BoneDry semantic bones to Godot 4 `SkeletonProfileHumanoid` standard bone names.
pub fn build_godot_humanoid_bonemap(rig: &RigGraph) -> BTreeMap<&'static str, String> {
    let mut map = BTreeMap::new();
    let pairs: &[(&'static str, &[&str])] = &[
        ("Root", &["root"]),
        ("Hips", &["pelvis", "hips"]),
        ("Spine", &["spine", "spine_01"]),
        ("Chest", &["chest", "spine_03"]),
        ("Head", &["head"]),
        ("LeftUpperLeg", &["thigh_L", "thigh_l"]),
        ("LeftLowerLeg", &["shin_L", "calf_l"]),
        ("LeftFoot", &["foot_L", "foot_l"]),
        ("RightUpperLeg", &["thigh_R", "thigh_r"]),
        ("RightLowerLeg", &["shin_R", "calf_r"]),
        ("RightFoot", &["foot_R", "foot_r"]),
        ("LeftUpperArm", &["upper_arm_L", "upperarm_l"]),
        ("LeftLowerArm", &["forearm_L", "lowerarm_l"]),
        ("RightUpperArm", &["upper_arm_R", "upperarm_r"]),
        ("RightLowerArm", &["forearm_R", "lowerarm_r"]),
    ];
    for &(godot_bone, cands) in pairs {
        for &c in cands {
            if let Some(l) = rig.link_by_name(c) {
                map.insert(godot_bone, l.name.clone());
                break;
            }
        }
    }
    map
}

/// Emit a native Godot 4 `.bonemap.tres` text resource targeting `SkeletonProfileHumanoid`.
pub fn emit_godot_bonemap_tres(rig: &RigGraph) -> String {
    let map = build_godot_humanoid_bonemap(rig);
    let mut out = String::with_capacity(1024);
    let _ = writeln!(out, "[gd_resource type=\"BoneMap\" load_steps=2 format=3]\n");
    let _ = writeln!(out, "[sub_resource type=\"SkeletonProfileHumanoid\" id=\"SkeletonProfileHumanoid_1\"]\n");
    let _ = writeln!(out, "[resource]");
    let _ = writeln!(out, "profile = SubResource(\"SkeletonProfileHumanoid_1\")");
    for (profile_bone, src_bone) in &map {
        let _ = writeln!(out, "bone_map/{profile_bone} = &\"{src_bone}\"");
    }
    out
}

fn companion_bonemap_path(base: &Path) -> PathBuf {
    let mut p = base.to_path_buf();
    let fname = base.file_name().and_then(|s| s.to_str()).unwrap_or("rig");
    let stem = fname.strip_suffix(".godot.glb").unwrap_or(fname);
    p.set_file_name(format!("{stem}.bonemap.tres"));
    p
}

pub struct GodotRigProfile;

impl RigProfileAddon for GodotRigProfile {
    fn id(&self) -> &str {
        "godot4.humanoid"
    }

    fn description(&self) -> &str {
        "Godot 4 SkeletonProfileHumanoid rig profile (RH Y-up meters, <=4 skin influences, .bonemap.tres)"
    }

    fn validate(&self, rig: &RigGraph) -> LintReport {
        let mut rep = LintReport::default();
        if !rig.skinned_meshes.is_empty() {
            let map = build_godot_humanoid_bonemap(rig);
            if !map.contains_key("Hips") {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "GODOT_MISSING_HIPS".into(),
                    message: "SkeletonProfileHumanoid expects a 'pelvis'/'hips' bone for retargeting".into(),
                    time_range: None,
                    links: Vec::new(),
                    contact_point: None,
                });
            }
        }
        rep
    }
}

pub struct GodotGlbExporter;

impl ExporterAddon for GodotGlbExporter {
    fn id(&self) -> &str {
        "godot.glb"
    }

    fn extensions(&self) -> &[&str] {
        &[".godot.glb"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let mut g_rig = ctx.rig.clone();
        let mut g_clip = ctx.clip.cloned();

        // Bake twist bones on arms for Godot 4 GPU LBS shader quality
        if !g_rig.skinned_meshes.is_empty() {
            for tname in ["forearm_L", "forearm_R"] {
                if let Some(lid) = g_rig.link_id(tname) {
                    let _ = bake_twist_bones(
                        &mut g_rig,
                        g_clip.as_mut(),
                        &TwistBakeSpec { limb_link: lid, count: 2 },
                    );
                }
            }
        }

        let glb_bytes = export_glb_bytes(&g_rig, g_clip.as_ref())?;
        let mut artifacts = vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: glb_bytes,
            mime: "model/gltf-binary".into(),
        }];

        // Emit SkeletonProfileHumanoid .bonemap.tres whenever humanoid bones are present
        let bmap = build_godot_humanoid_bonemap(&g_rig);
        if !bmap.is_empty() {
            let tres = emit_godot_bonemap_tres(&g_rig);
            artifacts.push(ExportArtifact {
                path: companion_bonemap_path(&ctx.requested_path),
                bytes: tres.into_bytes(),
                mime: "text/plain".into(),
            });
        }
        Ok(artifacts)
    }
}

/// First-party Forma-style Godot 4 addon: `.godot.glb` (RH Y-up meters, auto twist bones) +
/// native `.bonemap.tres` targeting `SkeletonProfileHumanoid`.
pub struct GodotAddon;

impl BoneDryAddon for GodotAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-godot".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "Godot 4 (.godot.glb + SkeletonProfileHumanoid .bonemap.tres) exporter & profile".into(),
            extensions: vec![".godot.glb".into()],
            profiles: vec!["godot4.humanoid".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![Box::new(GodotGlbExporter)]
    }

    fn rig_profiles(&self) -> Vec<Box<dyn RigProfileAddon>> {
        vec![Box::new(GodotRigProfile)]
    }
}
