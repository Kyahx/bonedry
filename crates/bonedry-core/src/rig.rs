use crate::cloth::{ClothGarment3D, GroomCurves3D};
use crate::gamedev::{EquippedProp3D, Socket3D};
use crate::math::{Mat3, Quat, Transform, Vec3};
use crate::mesh::TriMesh;
use serde::{Deserialize, Serialize};
use std::collections::{HashSet, VecDeque};
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct LinkId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct JointId(pub usize);

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MassProperties {
    pub mass: f64,
    pub volume: f64,
    pub density: f64,
    /// Center of mass in the link's local frame.
    pub com_local: Vec3,
    /// Exact 3x3 symmetric inertia tensor about CoM, expressed in the link's local frame.
    pub inertia_com: Mat3,
    /// Principal moments of inertia (Ix, Iy, Iz) in principal-axis frame.
    pub diag_inertia: Vec3,
    /// Rotation from principal-axis frame to link local frame (det(R) = +1).
    pub principal_quat: Quat,
    /// Maximum vertex distance from `com_local` (used for Rotational CA swept CCD).
    pub max_radius_from_com: f64,
    pub watertight: bool,
    pub winding_inverted: bool,
}

impl Default for MassProperties {
    fn default() -> Self {
        Self {
            mass: 1.0,
            volume: 1e-3,
            density: 1000.0,
            com_local: Vec3::ZERO,
            inertia_com: Mat3::from_diagonal(Vec3::splat(1e-3)),
            diag_inertia: Vec3::splat(1e-3),
            principal_quat: Quat::IDENTITY,
            max_radius_from_com: 0.1,
            watertight: true,
            winding_inverted: false,
        }
    }
}

/// Skinning deformation mode used for software preview & evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeformMode {
    Lbs,
    Dqs,
    Cor,
}

impl Default for DeformMode {
    fn default() -> Self {
        Self::Cor
    }
}

/// Skinned organic mesh bound to up to 4 skeletal bones per vertex (glTF 2.0 compatible)
/// with optional Le & Hodgins (2016) precomputed Centers of Rotation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SkinnedMesh {
    pub name: String,
    #[serde(skip)]
    pub mesh: Arc<TriMesh>,
    pub rest_world: Transform,
    /// Ordered skeleton bone links indexed by `joints[v][k]`.
    pub joint_links: Vec<LinkId>,
    /// Inverse bind transforms (`bone_rest_world^-1 * mesh_rest_world`) per joint in `joint_links`.
    pub inverse_bind_transforms: Vec<Transform>,
    /// Per-vertex up to 4 bone indices into `joint_links` (glTF `JOINTS_0`).
    pub joints: Vec<[u16; 4]>,
    /// Per-vertex normalized weights summing to 1.0 (glTF `WEIGHTS_0`).
    pub weights: Vec<[f32; 4]>,
    /// Optional Le & Hodgins (2016) precomputed optimal centers of rotation in mesh local space.
    pub cor_centers: Option<Vec<Vec3>>,
    pub deform_mode: DeformMode,
}

/// Clean Milestone 2 extension seam: Rigid in M1, Skinned (GVB / BoneHeat / CoR) in M2.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SkinBinding {
    Rigid {
        link_id: LinkId,
    },
    Skinned {
        joints: Vec<[u16; 4]>,
        weights: Vec<[f32; 4]>,
        cor_centers: Option<Vec<Vec3>>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Link {
    pub id: LinkId,
    pub name: String,
    #[serde(skip)]
    pub mesh: Option<Arc<TriMesh>>,
    /// Optional per-part convex collision hulls (e.g. `UCX_<part>_<idx>` from Hullyeah / Forma / UE).
    #[serde(skip)]
    pub collision_hulls: Vec<Arc<TriMesh>>,
    /// Optional per-part LOD meshes (e.g. `<part>_LOD1`, `<part>_LOD2` from Hullyeah).
    #[serde(skip)]
    pub lod_meshes: Vec<(u8, Arc<TriMesh>)>,
    pub rest_world: Transform,
    /// Optional bone tail offset in link local frame (for skeletal bones & GVB bone-segment rasterization).
    pub bone_tail_local: Option<Vec3>,
    pub inertial: MassProperties,
    pub is_static: bool,
    pub tags: Vec<String>,
    pub skin: SkinBinding,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum JointKind {
    Fixed,
    Hinge {
        /// Unit axis in parent local frame.
        axis: Vec3,
        /// Optional angular limits in radians `(lo, hi)`.
        range: Option<(f64, f64)>,
    },
    Slider {
        /// Unit axis in parent local frame.
        axis: Vec3,
        /// Optional stroke limits in meters `(lo, hi)`.
        range: Option<(f64, f64)>,
    },
    Ball {
        /// Maximum swing cone half-angle in radians.
        swing_limit: Option<f64>,
        /// Optional twist range around axis in radians `(lo, hi)`.
        twist_limit: Option<(f64, f64)>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Joint {
    pub id: JointId,
    pub name: String,
    pub parent: LinkId,
    pub child: LinkId,
    pub kind: JointKind,
    /// Anchor position in parent link's local frame.
    pub anchor_parent: Vec3,
    /// Anchor position in child link's local frame.
    pub anchor_child: Vec3,
    /// Joint axis in parent local frame (for Hinge/Slider/Ball reference).
    pub axis_parent: Vec3,
    /// Joint axis in child local frame (aligned with `axis_parent` at rest).
    pub axis_child: Vec3,
    /// Reference axis perpendicular to `axis_parent` in parent local frame.
    pub ref_parent: Vec3,
    /// Reference axis perpendicular to `axis_child` in child local frame.
    pub ref_child: Vec3,
    /// Relative rest orientation `q_parent_rest^-1 * q_child_rest`.
    pub rest_rel_rot: Quat,
    pub damping: f64,
    pub armature: f64,
    pub max_torque: Option<f64>,
    pub is_loop_closure: bool,
    /// Optional per-axis Euler `(lo, hi)` limits in radians (X, Y, Z), relative to the rest pose.
    #[serde(default)]
    pub euler_limits_rad: Option<[(f64, f64); 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum EqualityConstraint {
    Connect {
        name: String,
        link_a: LinkId,
        anchor_a: Vec3,
        link_b: LinkId,
        anchor_b: Vec3,
        compliance: f64,
    },
    Weld {
        name: String,
        link_a: LinkId,
        anchor_a: Vec3,
        link_b: LinkId,
        anchor_b: Vec3,
        rel_rot: Quat,
        compliance: f64,
    },
    GearCouple {
        name: String,
        master_joint: JointId,
        slave_joint: JointId,
        /// Ratio `rho` such that `(theta_slave - theta_slave0) = rho * (theta_master - theta_master0)`.
        ratio: f64,
        phase_offset: f64,
        compliance: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PistonSpec {
    pub name: String,
    pub base_link: LinkId,
    pub base_anchor: Vec3,
    pub target_link: LinkId,
    pub target_anchor: Vec3,
    pub cylinder_link: LinkId,
    pub rod_link: LinkId,
    pub stroke_range: (f64, f64),
    pub compliance: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TendonSpec {
    pub name: String,
    pub via_sites: Vec<(LinkId, Vec3)>,
    pub stiffness: f64,
    pub damping: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ActuatorSpec {
    pub name: String,
    pub joint: JointId,
    pub gear: f64,
    pub ctrl_range: Option<(f64, f64)>,
    pub kp: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigGraph {
    pub name: String,
    pub root: LinkId,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub equalities: Vec<EqualityConstraint>,
    pub pistons: Vec<PistonSpec>,
    pub tendons: Vec<TendonSpec>,
    pub actuators: Vec<ActuatorSpec>,
    pub contact_excludes: Vec<(LinkId, LinkId)>,
    /// Milestone 2 organic skinned meshes bound to `links` bones.
    pub skinned_meshes: Vec<SkinnedMesh>,
    /// 3D XPBD cloth garments attached to rig links.
    #[serde(default)]
    pub cloths: Vec<ClothGarment3D>,
    /// Guide-driven 3D hair/fur grooms (`UsdGeomBasisCurves`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub grooms: Vec<GroomCurves3D>,
    /// Named weapon/prop/VFX attachment sockets bound to rig links.
    #[serde(default)]
    pub sockets: Vec<Socket3D>,
    /// Visual/physical weapon & prop meshes equipped onto sockets.
    #[serde(default)]
    pub equipped_props: Vec<EquippedProp3D>,
}

impl RigGraph {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            root: LinkId(0),
            links: Vec::new(),
            joints: Vec::new(),
            equalities: Vec::new(),
            pistons: Vec::new(),
            tendons: Vec::new(),
            actuators: Vec::new(),
            contact_excludes: Vec::new(),
            skinned_meshes: Vec::new(),
            cloths: Vec::new(),
            grooms: Vec::new(),
            sockets: Vec::new(),
            equipped_props: Vec::new(),
        }
    }

    /// Add a skeletal bone defined by world-space `head` and `tail` positions and optional semantic tag.
    pub fn add_bone_world(
        &mut self,
        name: impl Into<String>,
        parent: Option<LinkId>,
        head_world: Vec3,
        tail_world: Vec3,
        tag: Option<String>,
    ) -> LinkId {
        let dir = tail_world - head_world;
        let len = dir.length().max(1e-4);
        let rot = if dir.length_sq() > 1e-12 {
            Quat::from_rotation_arc(Vec3::Z, dir / len)
        } else {
            Quat::IDENTITY
        };
        let id = LinkId(self.links.len());
        let is_root = parent.is_none() && self.links.is_empty();
        let mut tags = Vec::new();
        if let Some(t) = tag {
            tags.push(t);
        }
        self.links.push(Link {
            id,
            name: name.into(),
            mesh: None,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: Transform::from_pos_rot(head_world, rot),
            bone_tail_local: Some(Vec3::new(0.0, 0.0, len)),
            inertial: MassProperties {
                mass: 1.0,
                com_local: Vec3::new(0.0, 0.0, 0.5 * len),
                max_radius_from_com: 0.5 * len,
                ..MassProperties::default()
            },
            is_static: is_root,
            tags,
            skin: SkinBinding::Rigid { link_id: id },
        });
        if is_root {
            self.root = id;
        }
        if let Some(pid) = parent {
            let jname = format!("j_{}", self.links[id.0].name);
            self.add_joint_world(
                jname,
                pid,
                id,
                JointKind::Ball { swing_limit: None, twist_limit: None },
                head_world,
                Vec3::Y,
                0.1,
            );
        }
        id
    }

    /// Return world-space `(head, tail)` segment for a skeletal bone link.
    pub fn bone_segment_world(&self, link_id: LinkId) -> (Vec3, Vec3) {
        let link = &self.links[link_id.0];
        let head = link.rest_world.pos;
        if let Some(tail_loc) = link.bone_tail_local {
            return (head, link.rest_world.transform_point(tail_loc));
        }
        // Fallback: average child joint anchors, or small Z offset
        let mut sum = Vec3::ZERO;
        let mut cnt = 0usize;
        for j in &self.joints {
            if j.parent == link_id && !j.is_loop_closure {
                sum += link.rest_world.transform_point(j.anchor_parent);
                cnt += 1;
            }
        }
        if cnt > 0 {
            let avg = sum / (cnt as f64);
            if (avg - head).length() > 1e-4 {
                return (head, avg);
            }
        }
        (head, head + link.rest_world.transform_dir(Vec3::Z) * 0.1)
    }

    /// Find all links carrying semantic `tag` (e.g. `"leg_L"`, `"foot_R"`, `"tail"`).
    pub fn links_with_tag(&self, tag: &str) -> Vec<LinkId> {
        self.links
            .iter()
            .filter(|l| l.tags.iter().any(|t| t == tag))
            .map(|l| l.id)
            .collect()
    }

    pub fn link_by_name(&self, name: &str) -> Option<&Link> {
        self.links.iter().find(|l| l.name == name)
    }

    pub fn link_id(&self, name: &str) -> Option<LinkId> {
        self.link_by_name(name).map(|l| l.id)
    }

    pub fn joint_by_name(&self, name: &str) -> Option<&Joint> {
        self.joints.iter().find(|j| j.name == name)
    }

    pub fn joint_id(&self, name: &str) -> Option<JointId> {
        self.joint_by_name(name).map(|j| j.id)
    }

    /// Add a joint defined by world-space `anchor_world` and `axis_world` at rest pose.
    #[allow(clippy::too_many_arguments)]
    pub fn add_joint_world(
        &mut self,
        name: impl Into<String>,
        parent: LinkId,
        child: LinkId,
        kind: JointKind,
        anchor_world: Vec3,
        axis_world: Vec3,
        damping: f64,
    ) -> JointId {
        let p_tf = self.links[parent.0].rest_world;
        let c_tf = self.links[child.0].rest_world;
        let p_inv = p_tf.inverse_rigid();
        let c_inv = c_tf.inverse_rigid();

        let anchor_parent = p_inv.transform_point(anchor_world);
        let anchor_child = c_inv.transform_point(anchor_world);
        let axis_w = axis_world.normalize_or_zero();
        let axis_w = if axis_w.length_sq() < 0.5 { Vec3::Z } else { axis_w };
        let ref_w = axis_w.any_orthogonal();

        let axis_parent = p_inv.transform_dir(axis_w).normalize_or_zero();
        let axis_child = c_inv.transform_dir(axis_w).normalize_or_zero();
        let ref_parent = p_inv.transform_dir(ref_w).normalize_or_zero();
        let ref_child = c_inv.transform_dir(ref_w).normalize_or_zero();
        let rest_rel_rot = p_tf.rot.conjugate().mul(c_tf.rot).normalize();

        // Rewrite local axis inside JointKind for consistency.
        let kind_local = match kind {
            JointKind::Fixed => JointKind::Fixed,
            JointKind::Hinge { range, .. } => JointKind::Hinge { axis: axis_parent, range },
            JointKind::Slider { range, .. } => JointKind::Slider { axis: axis_parent, range },
            JointKind::Ball { swing_limit, twist_limit } => {
                JointKind::Ball { swing_limit, twist_limit }
            }
        };

        // Detect if `child` already has a parent in the tree => mark as loop closure.
        let is_loop_closure = self.joints.iter().any(|j| j.child == child) || child == self.root;

        let id = JointId(self.joints.len());
        self.joints.push(Joint {
            id,
            name: name.into(),
            parent,
            child,
            kind: kind_local,
            anchor_parent,
            anchor_child,
            axis_parent,
            axis_child,
            ref_parent,
            ref_child,
            rest_rel_rot,
            damping,
            armature: 0.0,
            max_torque: None,
            is_loop_closure,
            euler_limits_rad: None,
        });
        self.add_contact_exclude(parent, child);
        id
    }

    pub fn add_contact_exclude(&mut self, a: LinkId, b: LinkId) {
        let pair = if a.0 <= b.0 { (a, b) } else { (b, a) };
        if !self.contact_excludes.contains(&pair) {
            self.contact_excludes.push(pair);
        }
    }

    pub fn is_contact_excluded(&self, a: LinkId, b: LinkId) -> bool {
        if a == b {
            return true;
        }
        let pair = if a.0 <= b.0 { (a, b) } else { (b, a) };
        self.contact_excludes.contains(&pair)
    }

    pub fn total_mass(&self) -> f64 {
        self.links.iter().map(|l| l.inertial.mass).sum()
    }

    /// Compute BFS spanning-tree joints rooted at `self.root` and any leftover loop-closure joints.
    pub fn partition_spanning_tree(&self) -> (Vec<JointId>, Vec<JointId>) {
        let mut visited = HashSet::new();
        let mut queue = VecDeque::new();
        let mut tree_joints = Vec::new();
        let mut loop_joints = Vec::new();
        let mut used_joint = vec![false; self.joints.len()];

        if !self.links.is_empty() {
            visited.insert(self.root);
            queue.push_back(self.root);
        }

        while let Some(u) = queue.pop_front() {
            for j in &self.joints {
                if used_joint[j.id.0] {
                    continue;
                }
                if j.parent == u && !visited.contains(&j.child) {
                    visited.insert(j.child);
                    queue.push_back(j.child);
                    used_joint[j.id.0] = true;
                    tree_joints.push(j.id);
                }
            }
        }

        for j in &self.joints {
            if !used_joint[j.id.0] {
                loop_joints.push(j.id);
            }
        }
        (tree_joints, loop_joints)
    }

    /// Set joint limits on the tree joint that drives `child_link`.
    /// `euler_deg` gives `(lo, hi)` degrees per X, Y, Z axis; `cone_deg` and `twist_deg` need a ball joint.
    pub fn set_bone_limits(
        &mut self,
        child_link: LinkId,
        euler_deg: Option<[(f64, f64); 3]>,
        cone_deg: Option<f64>,
        twist_deg: Option<(f64, f64)>,
    ) -> Result<(), String> {
        let link_name = self.links[child_link.0].name.clone();
        let j = self
            .joints
            .iter_mut()
            .find(|j| j.child == child_link && !j.is_loop_closure)
            .ok_or_else(|| format!("bone '{link_name}': limits need a parent joint"))?;
        let ordered = |(a, b): (f64, f64)| if a <= b { (a, b) } else { (b, a) };
        if let Some(axes) = euler_deg {
            j.euler_limits_rad = Some(axes.map(|r| {
                let (lo, hi) = ordered(r);
                (lo.to_radians(), hi.to_radians())
            }));
        }
        if cone_deg.is_none() && twist_deg.is_none() {
            return Ok(());
        }
        match &mut j.kind {
            JointKind::Ball { swing_limit, twist_limit } => {
                if let Some(c) = cone_deg {
                    *swing_limit = Some(c.abs().to_radians());
                }
                if let Some(t) = twist_deg {
                    let (lo, hi) = ordered(t);
                    *twist_limit = Some((lo.to_radians(), hi.to_radians()));
                }
                Ok(())
            }
            _ => Err(format!("bone '{link_name}': cone= and twist= need a ball joint")),
        }
    }

    /// Exclude every pair of links in the subtree under `root` (root included) from self-collision.
    pub fn exclude_subtree_collisions(&mut self, root: LinkId) {
        let mut subtree = vec![root];
        let mut seen = HashSet::new();
        seen.insert(root);
        let mut q = VecDeque::new();
        q.push_back(root);
        while let Some(u) = q.pop_front() {
            for j in &self.joints {
                if !j.is_loop_closure && j.parent == u && seen.insert(j.child) {
                    subtree.push(j.child);
                    q.push_back(j.child);
                }
            }
        }
        for i in 0..subtree.len() {
            for k in (i + 1)..subtree.len() {
                self.add_contact_exclude(subtree[i], subtree[k]);
            }
        }
    }

    /// Copy every bone whose name ends in `from` to the other side (`y -> -y`, Z-up), renamed to end in `to`.
    /// Keeps hierarchy, tags, joint limits and contact excludes. Bones whose twin already exists are skipped.
    /// Returns `(bones with the suffix, bones created)`.
    pub fn mirror_bones(&mut self, from: &str, to: &str) -> (usize, usize) {
        fn swap_suffix(name: &str, from: &str, to: &str) -> Option<String> {
            name.strip_suffix(from).map(|rest| format!("{rest}{to}"))
        }
        // Parents and tags may use a different side convention than the bones being mirrored.
        fn swap_side(name: &str, from: &str, to: &str) -> String {
            [(from, to), ("_L", "_R"), (".L", ".R"), ("_l", "_r")]
                .iter()
                .find_map(|(a, b)| swap_suffix(name, a, b))
                .unwrap_or_else(|| name.to_string())
        }

        let orig_len = self.links.len();
        let (mut matched, mut created) = (0usize, 0usize);
        for i in 0..orig_len {
            let src_name = self.links[i].name.clone();
            let Some(dst_name) = swap_suffix(&src_name, from, to) else {
                continue;
            };
            matched += 1;
            if self.link_id(&dst_name).is_some() {
                continue;
            }
            let src_id = LinkId(i);
            let (head, tail) = self.bone_segment_world(src_id);
            let dst_head = Vec3::new(head.x, -head.y, head.z);
            let dst_tail = Vec3::new(tail.x, -tail.y, tail.z);
            let src_joint = self
                .joints
                .iter()
                .find(|j| j.child == src_id && !j.is_loop_closure)
                .cloned();
            let dst_parent = src_joint.as_ref().map(|j| {
                let pname = &self.links[j.parent.0].name;
                let swapped = swap_side(pname, from, to);
                if swapped == *pname {
                    j.parent
                } else {
                    self.link_id(&swapped).unwrap_or(j.parent)
                }
            });
            let dst_tag = self.links[i].tags.first().map(|t| swap_side(t, from, to));
            let dst_id = self.add_bone_world(dst_name, dst_parent, dst_head, dst_tail, dst_tag);
            if let Some(sj) = src_joint {
                // Mirroring across XZ flips rotations about X and Z; rotations about Y keep their sign.
                let euler = sj.euler_limits_rad.map(|[rx, ry, rz]| {
                    [
                        (-rx.1.to_degrees(), -rx.0.to_degrees()),
                        (ry.0.to_degrees(), ry.1.to_degrees()),
                        (-rz.1.to_degrees(), -rz.0.to_degrees()),
                    ]
                });
                let (cone, twist) = match sj.kind {
                    JointKind::Ball { swing_limit, twist_limit } => (
                        swing_limit.map(f64::to_degrees),
                        twist_limit.map(|(lo, hi)| (-hi.to_degrees(), -lo.to_degrees())),
                    ),
                    _ => (None, None),
                };
                // The twin is a fresh ball joint, so this cannot fail.
                let _ = self.set_bone_limits(dst_id, euler, cone, twist);
            }
            created += 1;
        }

        let mut pairs = Vec::new();
        for &(a, b) in &self.contact_excludes {
            let ma = swap_suffix(&self.links[a.0].name, from, to).and_then(|n| self.link_id(&n));
            let mb = swap_suffix(&self.links[b.0].name, from, to).and_then(|n| self.link_id(&n));
            match (ma, mb) {
                (Some(la), Some(lb)) => pairs.push((la, lb)),
                (Some(la), None) => pairs.push((la, b)),
                (None, Some(lb)) => pairs.push((a, lb)),
                (None, None) => {}
            }
        }
        for (a, b) in pairs {
            self.add_contact_exclude(a, b);
        }
        (matched, created)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mirror_bones_copies_limits_and_subtree_excludes() {
        let mut rig = RigGraph::new("mirror_test");
        let hips = rig.add_bone_world("hips", None, Vec3::ZERO, Vec3::new(0.0, 0.0, 0.2), None);
        let sh = rig.add_bone_world(
            "shoulder_L",
            Some(hips),
            Vec3::new(0.0, 0.1, 0.5),
            Vec3::new(0.0, 0.2, 0.5),
            Some("arm_L".into()),
        );
        let arm = rig.add_bone_world(
            "upper_arm_L",
            Some(sh),
            Vec3::new(0.0, 0.2, 0.5),
            Vec3::new(0.0, 0.4, 0.3),
            Some("arm_L".into()),
        );
        let hand = rig.add_bone_world(
            "hand_L",
            Some(arm),
            Vec3::new(0.0, 0.4, 0.3),
            Vec3::new(0.0, 0.5, 0.2),
            None,
        );
        rig.add_bone_world(
            "index_01_L",
            Some(hand),
            Vec3::new(0.02, 0.5, 0.2),
            Vec3::new(0.02, 0.55, 0.15),
            None,
        );
        rig.set_bone_limits(
            arm,
            Some([(-60.0, 40.0), (-30.0, 90.0), (-15.0, 25.0)]),
            Some(95.0),
            Some((-90.0, 70.0)),
        )
        .unwrap();
        rig.exclude_subtree_collisions(hand);

        assert_eq!(rig.mirror_bones("_L", "_R"), (4, 4));
        let r_arm = rig.link_id("upper_arm_R").unwrap();
        let (rh, rt) = rig.bone_segment_world(r_arm);
        assert!((rh.y + 0.2).abs() < 1e-6 && (rt.y + 0.4).abs() < 1e-6);
        assert_eq!(rig.links[r_arm.0].tags, vec!["arm_R".to_string()]);
        let r_hand = rig.link_id("hand_R").unwrap();
        let r_idx = rig.link_id("index_01_R").unwrap();
        assert!(rig.is_contact_excluded(r_hand, r_idx));

        // A second call finds the twins and creates nothing.
        assert_eq!(rig.mirror_bones("_L", "_R"), (4, 0));
        // Prefixes are not sides: nothing ends in "left".
        assert_eq!(rig.mirror_bones("left", "right"), (0, 0));

        // A `.L` child of an `_L` parent re-parents onto the `_R` twin.
        rig.add_bone_world(
            "hold_palm.L",
            Some(rig.link_id("hand_L").unwrap()),
            Vec3::new(0.0, 0.52, 0.2),
            Vec3::new(0.03, 0.52, 0.17),
            None,
        );
        assert_eq!(rig.mirror_bones(".L", ".R"), (1, 1));
        let r_palm = rig.link_id("hold_palm.R").unwrap();
        let pj = rig.joints.iter().find(|j| j.child == r_palm && !j.is_loop_closure).unwrap();
        assert_eq!(pj.parent, r_hand);

        let rj = rig.joints.iter().find(|j| j.child == r_arm).unwrap();
        let lim = rj.euler_limits_rad.unwrap();
        assert!((lim[0].0.to_degrees() + 40.0).abs() < 1e-9);
        assert!((lim[0].1.to_degrees() - 60.0).abs() < 1e-9);
        assert!((lim[1].0.to_degrees() + 30.0).abs() < 1e-9);
        assert!((lim[2].0.to_degrees() + 25.0).abs() < 1e-9);
        let JointKind::Ball { swing_limit: Some(cone), twist_limit: Some((tlo, thi)) } = rj.kind else {
            panic!("expected ball limits on the twin");
        };
        assert!((cone.to_degrees() - 95.0).abs() < 1e-9);
        assert!((tlo.to_degrees() + 70.0).abs() < 1e-9 && (thi.to_degrees() - 90.0).abs() < 1e-9);
    }
}
