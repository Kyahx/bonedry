//! 3D `keyframe()` clips: world-aligned bone keys resolved when the clip ends, with `foot_lock(bone=)`
//! windows (heel-strike -> foot-flat -> ball-pivot roll + 2-bone leg IK), single-bone
//! `look_at(bone=)`, in-clip side mirroring (`mirror_clip(from=, to=, shift=)`) and
//! `rotation_constraint()` rules. The 2D form lives in [`crate::d2`] (`Keyframe2DSpec`).

use crate::procedural::EaseMode;
use bonedry_core::{
    side_and_flip, Clip, Joint, JointKind, LinkId, LinkTrack, MorphTrack, Quat, RigGraph, Side,
    Transform, Vec3,
};
use bonedry_solve::solve_two_bone_ik;

/// What a 3D keyframe drives: a bone delta or a morph target weight. Solvers skip variants they
/// do not handle.
#[derive(Debug, Clone)]
pub enum KeyframeChannel3D {
    /// Bone delta from rest, in the rest pose's world-aligned axes (`+X` forward, `+Y` left, `+Z` up);
    /// not a parent-local override (unlike the 2D keyframe, which sets values).
    Bone {
        link: LinkId,
        /// Euler angles `(rx, ry, rz)` in degrees (`Qz(rz) * Qy(ry) * Qx(rx)`).
        rot_deg: Option<Vec3>,
        /// Axial rotation in degrees around the bone's rest head->tail shaft, applied before `rot_deg`.
        twist_deg: Option<f64>,
        /// Translation offset `(x, y, z)` in meters.
        offset_m: Option<Vec3>,
    },
    /// Weight of the sculpted morph target `target` (`keyframe(morph=, weight=)`), on every mesh that has it.
    Morph { target: String, weight: f64 },
}

/// One 3D keyframe at `time` seconds; `ease` shapes the segment that ends at this key.
#[derive(Debug, Clone)]
pub struct Keyframe3DSpec {
    pub time: f64,
    pub channel: KeyframeChannel3D,
    pub ease: EaseMode,
}

/// `foot_lock(bone=, from=, to=, fade=)`: plant `foot_link` on the floor over `[from, to]` and
/// release it smoothly over `fade` seconds, with heel-toe roll and 2-bone leg IK.
#[derive(Debug, Clone)]
pub struct FootLockWindow3D {
    pub foot_link: LinkId,
    /// Toe bone used for the roll; `None` = first child of the foot.
    pub toes_link: Option<LinkId>,
    pub from: f64,
    pub to: f64,
    pub fade: f64,
    /// Knee bend direction from the hip, in world axes (the IK pole); see [`DEFAULT_KNEE_POLE`].
    pub pole: Vec3,
    /// Heel distance behind the ankle in meters; `None` = 0.035 m scaled by leg length.
    pub heel_m: Option<f64>,
    /// Reach margin below full leg extension in meters; `None` = 0.002 m scaled by leg length.
    pub margin_m: Option<f64>,
}

/// Default knee pole: forward and slightly down from the hip (`+X` forward, human knee).
pub const DEFAULT_KNEE_POLE: Vec3 = Vec3 { x: 0.6, y: 0.0, z: -0.1 };
/// Leg length (thigh + shin, meters) the foot-lock heel offset and reach margin are tuned for;
/// both scale with the rig's own leg length.
pub const FOOT_LOCK_REF_LEG_M: f64 = 0.84;
const HEEL_BACK_M: f64 = 0.035;
const REACH_MARGIN_M: f64 = 0.002;
/// Largest heel lift (degrees) of the ball-pivot push-off; an angle, so it does not scale.
const MAX_HEEL_LIFT_DEG: f64 = 65.0;

/// `look_at(bone=, target=, weight=, axis=)`: turn one bone so its local `axis` points at a world point.
#[derive(Debug, Clone)]
pub struct LookAtBone3D {
    pub link: LinkId,
    pub target_world: Vec3,
    pub weight: f64,
    /// Aim axis in the bone's local frame (upstream `look_at` uses `+X`; bones built by
    /// `bone()` run along local `+Z`).
    pub axis_local: Vec3,
}

/// `rotation_constraint(mode=)`: rules that couple keyed bone rotations. They act on the keyed
/// deltas `d(bone)` at every sample, in script order, before joint limits and FK. `q^r` is the
/// rotation `q` scaled to `r` of its angle about the same axis.
#[derive(Debug, Clone)]
pub enum RotationConstraint3D {
    /// `mode="follow"`: `d(link) = d(link) * d(source)^ratio`; the link keeps its own keys and adds
    /// `ratio` of the source's rotation (finger DIP following PIP, corrective helper bones).
    Follow {
        source: LinkId,
        link: LinkId,
        ratio: f64,
    },
    /// `mode="share"`: `p = d(source)^ratio; d(link) = d(link) * p; d(source) = p^-1 * d(source)`;
    /// moves `ratio` of the source's rotation up onto `link` (its parent, e.g. upper arm onto
    /// shoulder), so the source's end pose stays about the same.
    Share {
        source: LinkId,
        link: LinkId,
        ratio: f64,
    },
    /// `mode="spread"`: `t = d(l1) * d(l2) * ... * d(ln)`; every `d(li) = t^(1/n)`; spreads the
    /// chain's keyed rotation evenly over its links (spine -> chest -> upper chest).
    Spread { links: Vec<LinkId> },
}

/// Pending 3D keyframe data of one `animate()` clip, resolved when the clip ends.
#[derive(Debug, Clone, Default)]
pub struct KeyframeSet3D {
    pub keys: Vec<Keyframe3DSpec>,
    pub foot_locks: Vec<FootLockWindow3D>,
    pub look_ats: Vec<LookAtBone3D>,
    pub rotation_constraints: Vec<RotationConstraint3D>,
    /// `animate(speed=)`: in-place travel speed; locked feet glide backward along `-X` at it.
    pub in_place_speed_mps: Option<f64>,
    /// Ease names that are not in the vocabulary (eased as smoothstep, reported by lint).
    pub unknown_eases: Vec<String>,
}

impl KeyframeSet3D {
    /// `true` when a bone key, foot-lock window, look-at or rotation constraint is pending
    /// (work that makes the bone motion); morph weight keys alone do not count.
    #[must_use]
    pub fn has_bone_work(&self) -> bool {
        self.keys.iter().any(|k| matches!(k.channel, KeyframeChannel3D::Bone { .. }))
            || !self.foot_locks.is_empty()
            || !self.look_ats.is_empty()
            || !self.rotation_constraints.is_empty()
    }

    /// `true` when no keyframe, foot-lock window, look-at or rotation constraint is pending.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
            && self.foot_locks.is_empty()
            && self.look_ats.is_empty()
            && self.rotation_constraints.is_empty()
    }
}

/// Copy keys and foot-lock windows of `from`-side bones (Blender side names: `thigh_L`, `thigh.L`,
/// `leftFoot`, ...) onto their other-side twins in the same clip, mirrored across the XZ plane
/// (`Y -> -Y`) and phase-shifted by `shift_frac * duration`.
pub fn mirror_keyframes_3d(
    rig: &RigGraph,
    set: &mut KeyframeSet3D,
    from: Side,
    shift_frac: f64,
    duration: f64,
    looped: bool,
) {
    let shift = shift_frac * duration;
    let map_name = |name: &str| -> Option<LinkId> {
        match side_and_flip(name) {
            Some((side, flipped)) if side == from => rig.link_id(&flipped),
            _ => None,
        }
    };
    let wrap_t = |t: f64| -> f64 {
        let mut tt = t + shift;
        if looped && duration > 1e-9 {
            tt = tt.rem_euclid(duration);
        }
        tt
    };

    let orig_keys = set.keys.clone();
    for k in &orig_keys {
        let KeyframeChannel3D::Bone {
            link,
            rot_deg,
            twist_deg,
            offset_m,
        } = &k.channel
        else {
            continue;
        };
        let Some(dst) = map_name(&rig.links[link.0].name) else {
            continue;
        };
        let channel = KeyframeChannel3D::Bone {
            link: dst,
            rot_deg: rot_deg.map(|r| Vec3::new(-r.x, r.y, -r.z)),
            twist_deg: twist_deg.map(|t| -t),
            offset_m: offset_m.map(|m| Vec3::new(m.x, -m.y, m.z)),
        };
        set.keys.push(Keyframe3DSpec {
            time: wrap_t(k.time),
            channel: channel.clone(),
            ease: k.ease,
        });
        // Keep seamless loop endpoints when wrapping lands at t == 0
        if looped && wrap_t(k.time).abs() < 1e-6 && duration > 1e-9 {
            set.keys.push(Keyframe3DSpec {
                time: duration,
                channel,
                ease: k.ease,
            });
        }
    }

    let orig_locks = set.foot_locks.clone();
    for p in &orig_locks {
        let Some(dst_foot) = map_name(&rig.links[p.foot_link.0].name) else {
            continue;
        };
        let dst_toes = p.toes_link.and_then(|ti| map_name(&rig.links[ti.0].name));
        let from = wrap_t(p.from);
        // Keep a monotonic [from, from + span] so the cyclic window weight handles wraparound
        set.foot_locks.push(FootLockWindow3D {
            foot_link: dst_foot,
            toes_link: dst_toes,
            from,
            to: from + (p.to - p.from).max(0.0),
            fade: p.fade,
            pole: Vec3::new(p.pole.x, -p.pole.y, p.pole.z),
            heel_m: p.heel_m,
            margin_m: p.margin_m,
        });
    }
}

fn quat_pow(q: Quat, exp: f64) -> Quat {
    let qn = if q.w < 0.0 { q.neg_sign() } else { q }.normalize();
    let v = qn.vec();
    let v_len = v.length();
    if v_len < 1e-12 || exp.abs() < 1e-12 {
        return Quat::IDENTITY;
    }
    let ang = 2.0 * v_len.atan2(qn.w);
    Quat::from_axis_angle(v / v_len, ang * exp)
}

fn euler_deg_to_quat(deg: Vec3) -> Quat {
    Quat::from_euler_xyz(deg.x.to_radians(), deg.y.to_radians(), deg.z.to_radians())
}

fn clamp_delta_to_joint_limits(delta: Quat, bone_axis_world: Vec3, joint: &Joint) -> (Quat, f64) {
    let mut q = delta.normalize();
    let mut max_exceed = 0.0f64;

    if let JointKind::Ball {
        swing_limit,
        twist_limit,
    } = joint.kind
    {
        if swing_limit.is_some() || twist_limit.is_some() {
            let u = bone_axis_world.normalize_or_zero();
            if u.length_sq() > 0.5 {
                let (mut q_swing, mut q_twist) = q.swing_twist(u);
                let mut changed = false;
                if let Some(smax) = swing_limit {
                    let sq = if q_swing.w < 0.0 {
                        q_swing.neg_sign()
                    } else {
                        q_swing
                    };
                    let v = sq.vec();
                    let vl = v.length();
                    let ang = 2.0 * vl.atan2(sq.w);
                    if ang > smax && vl > 1e-12 {
                        max_exceed = max_exceed.max(ang - smax);
                        q_swing = Quat::from_axis_angle(v / vl, smax);
                        changed = true;
                    }
                }
                if let Some((tlo, thi)) = twist_limit {
                    let tq = if q_twist.w < 0.0 {
                        q_twist.neg_sign()
                    } else {
                        q_twist
                    };
                    let tang = 2.0 * tq.vec().dot(u).atan2(tq.w);
                    if tang < tlo {
                        max_exceed = max_exceed.max(tlo - tang);
                        q_twist = Quat::from_axis_angle(u, tlo);
                        changed = true;
                    } else if tang > thi {
                        max_exceed = max_exceed.max(tang - thi);
                        q_twist = Quat::from_axis_angle(u, thi);
                        changed = true;
                    }
                }
                if changed {
                    q = q_swing.mul(q_twist).normalize();
                }
            }
        }
    }

    (q, max_exceed)
}

fn build_parent_and_topo(rig: &RigGraph) -> (Vec<Option<usize>>, Vec<usize>) {
    let n = rig.links.len();
    let mut parent_of = vec![None; n];
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); n];
    for j in &rig.joints {
        if j.is_loop_closure {
            continue;
        }
        if parent_of[j.child.0].is_none() && j.parent != j.child {
            parent_of[j.child.0] = Some(j.parent.0);
            children[j.parent.0].push(j.child.0);
        }
    }
    let mut topo = Vec::with_capacity(n);
    let mut stack: Vec<usize> = (0..n).filter(|&i| parent_of[i].is_none()).collect();
    while let Some(u) = stack.pop() {
        topo.push(u);
        for &c in children[u].iter().rev() {
            stack.push(c);
        }
    }
    for i in 0..n {
        if !topo.contains(&i) {
            topo.push(i);
        }
    }
    (parent_of, topo)
}

/// Sample a sorted key channel at `t` (looped clips wrap from the last key back to the first).
fn sample_channel<T: Copy>(
    ch: &[(f64, T, EaseMode)],
    t: f64,
    duration: f64,
    looped: bool,
    identity: T,
    mix: impl Fn(T, T, f64) -> T,
) -> T {
    if ch.is_empty() {
        return identity;
    }
    if ch.len() == 1 {
        return ch[0].1;
    }
    let t_q = if looped && duration > 1e-9 {
        t.rem_euclid(duration)
    } else {
        t.clamp(0.0, duration)
    };
    for w in ch.windows(2) {
        let (t0, v0, _) = w[0];
        let (t1, v1, ease1) = w[1];
        if t_q >= t0 - 1e-9 && t_q <= t1 + 1e-9 {
            let span = (t1 - t0).max(1e-9);
            let u = ((t_q - t0) / span).clamp(0.0, 1.0);
            return mix(v0, v1, ease1.eval(u));
        }
    }
    if looped && duration > 1e-9 {
        let (t_last, v_last, _) = *ch.last().unwrap();
        let (t_first, v_first, ease_first) = ch[0];
        let span = (duration - t_last + t_first).max(1e-9);
        let dt = if t_q >= t_last {
            t_q - t_last
        } else {
            duration - t_last + t_q
        };
        let u = (dt / span).clamp(0.0, 1.0);
        return mix(v_last, v_first, ease_first.eval(u));
    }
    if t_q < ch[0].0 {
        ch[0].1
    } else {
        ch.last().unwrap().1
    }
}

fn smoothstep01(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// Weight of a foot-lock window at `t` and the loop-cycle offset `k` it came from.
fn window_weight(p: &FootLockWindow3D, t: f64, duration: f64, looped: bool) -> Option<(f64, f64)> {
    let mut best: Option<(f64, f64)> = None;
    let cycles: &[f64] = if looped { &[-1.0, 0.0, 1.0] } else { &[0.0] };
    for &k in cycles {
        let tt = t + k * duration;
        let w = if tt >= p.from - 1e-9 && tt <= p.to + 1e-9 {
            1.0
        } else if p.fade > 1e-9 && tt > p.to && tt < p.to + p.fade {
            1.0 - smoothstep01((tt - p.to) / p.fade)
        } else {
            0.0
        };
        if w > best.map_or(0.0, |b| b.0) {
            best = Some((w, k));
        }
    }
    best
}

fn align_bone_rot(rest_rot: Quat, rest_dir_world: Vec3, new_dir_world: Vec3) -> Quat {
    Quat::from_rotation_arc(rest_dir_world, new_dir_world)
        .mul(rest_rot)
        .normalize()
}

fn elev_deg(v: Vec3) -> f64 {
    v.z.atan2((v.x * v.x + v.y * v.y).sqrt()).to_degrees()
}

/// Turn `pose` so its local `axis_local` points at `target_world`, blended by `weight`.
fn look_at_bone_pose(pose: &mut Transform, axis_local: Vec3, target_world: Vec3, weight: f64) {
    let cur_dir = pose.rot.rotate_vec3(axis_local).normalize_or_zero();
    let tgt_dir = (target_world - pose.pos).normalize_or_zero();
    if cur_dir.length_sq() > 0.5 && tgt_dir.length_sq() > 0.5 {
        let dq = Quat::from_rotation_arc(cur_dir, tgt_dir);
        let target_rot = dq.mul(pose.rot).normalize();
        pose.rot = pose.rot.slerp(target_rot, weight.clamp(0.0, 1.0)).normalize();
    }
}

/// `look_at(bone=)` on a finished clip: turn one bone's local `axis_local` toward `target_world`
/// on every frame (children keep their own tracks, as in the keyframe solve).
pub fn apply_look_at_bone_3d(clip: &mut Clip, la: &LookAtBone3D) {
    let link = la.link;
    let Some(tr) = clip.link_tracks.iter_mut().find(|t| t.link_id == link) else {
        return;
    };
    for fi in 0..tr.rotations.len() {
        let mut pose = Transform::from_pos_rot(tr.positions[fi], tr.rotations[fi]);
        look_at_bone_pose(&mut pose, la.axis_local, la.target_world, la.weight);
        tr.rotations[fi] = if fi > 0 {
            pose.rot.align_hemisphere(tr.rotations[fi - 1])
        } else {
            pose.rot
        };
    }
}

/// Resolve a keyframed 3D clip: sample keys, apply rotation constraints and joint limits, run FK, then the
/// foot-lock windows (heel-toe roll + 2-bone leg IK) and single-bone look-ats on every frame.
#[must_use]
pub fn generate_keyframe_clip_3d(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    set: &KeyframeSet3D,
) -> Clip {
    let n_links = rig.links.len();
    let mut clip = Clip::new(name, duration, fps, looped);
    clip.declared_speed_mps = set.in_place_speed_mps;
    clip.unknown_eases = set.unknown_eases.clone();

    let (parent_of, topo) = build_parent_and_topo(rig);
    let mut children_of: Vec<Vec<usize>> = vec![Vec::new(); n_links];
    for (ci, po) in parent_of.iter().enumerate() {
        if let Some(p) = po {
            children_of[*p].push(ci);
        }
    }

    let rest_segs: Vec<(Vec3, Vec3)> = rig
        .links
        .iter()
        .map(|l| rig.bone_segment_world(l.id))
        .collect();
    let rest_dirs: Vec<Vec3> = rest_segs
        .iter()
        .map(|(h, t)| {
            let d = (*t - *h).normalize_or_zero();
            if d.length_sq() > 0.5 {
                d
            } else {
                Vec3::Z
            }
        })
        .collect();
    let joint_by_child: Vec<Option<usize>> = (0..n_links)
        .map(|ci| {
            rig.joints
                .iter()
                .position(|j| j.child.0 == ci && !j.is_loop_closure)
        })
        .collect();
    let rest_local_pos: Vec<Vec3> = (0..n_links)
        .map(|i| match parent_of[i] {
            Some(p) => rig.links[p]
                .rest_world
                .inverse_rigid()
                .transform_point(rig.links[i].rest_world.pos),
            None => rig.links[i].rest_world.pos,
        })
        .collect();

    // Channels per link, sorted by time
    let mut rot_ch: Vec<Vec<(f64, Quat, EaseMode)>> = vec![Vec::new(); n_links];
    let mut mov_ch: Vec<Vec<(f64, Vec3, EaseMode)>> = vec![Vec::new(); n_links];
    for k in &set.keys {
        let KeyframeChannel3D::Bone {
            link,
            rot_deg,
            twist_deg,
            offset_m,
        } = &k.channel
        else {
            continue;
        };
        if link.0 >= n_links {
            continue;
        }
        if rot_deg.is_some() || twist_deg.is_some() {
            let q_rot = rot_deg.map(euler_deg_to_quat).unwrap_or(Quat::IDENTITY);
            let q_tw = twist_deg
                .map(|d| Quat::from_axis_angle(rest_dirs[link.0], d.to_radians()))
                .unwrap_or(Quat::IDENTITY);
            rot_ch[link.0].push((k.time, q_rot.mul(q_tw).normalize(), k.ease));
        }
        if let Some(m) = offset_m {
            mov_ch[link.0].push((k.time, *m, k.ease));
        }
    }
    for ch in &mut rot_ch {
        ch.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Shortest path between adjacent keys
        for i in 1..ch.len() {
            ch[i].1 = ch[i].1.align_hemisphere(ch[i - 1].1);
        }
    }
    for ch in &mut mov_ch {
        ch.sort_by(|a, b| a.0.total_cmp(&b.0));
    }

    // Base FK world poses at any time `t` (deltas clamped to joint limits)
    let eval_base_fk_with_exceed = |t: f64| -> (Vec<Transform>, Vec<(usize, f64)>) {
        let mut deltas: Vec<Quat> = (0..n_links)
            .map(|i| {
                sample_channel(&rot_ch[i], t, duration, looped, Quat::IDENTITY, |a, b, u| {
                    a.slerp(b, u)
                })
            })
            .collect();
        let moves: Vec<Vec3> = (0..n_links)
            .map(|i| {
                sample_channel(&mov_ch[i], t, duration, looped, Vec3::ZERO, |a, b, u| {
                    a.lerp(b, u)
                })
            })
            .collect();

        for rule in &set.rotation_constraints {
            match rule {
                RotationConstraint3D::Spread { links } if !links.is_empty() => {
                    let total = links
                        .iter()
                        .filter(|l| l.0 < n_links)
                        .fold(Quat::IDENTITY, |acc, l| acc.mul(deltas[l.0]));
                    let each = quat_pow(total, 1.0 / (links.len() as f64));
                    for l in links {
                        if l.0 < n_links {
                            deltas[l.0] = each;
                        }
                    }
                }
                RotationConstraint3D::Follow { source, link, ratio }
                    if link.0 < n_links && source.0 < n_links =>
                {
                    let add = quat_pow(deltas[source.0], *ratio);
                    deltas[link.0] = deltas[link.0].mul(add).normalize();
                }
                RotationConstraint3D::Share { source, link, ratio }
                    if source.0 < n_links && link.0 < n_links =>
                {
                    let part = quat_pow(deltas[source.0], *ratio);
                    deltas[link.0] = deltas[link.0].mul(part).normalize();
                    deltas[source.0] = part.conjugate().mul(deltas[source.0]).normalize();
                }
                _ => {}
            }
        }

        let mut exceeds = Vec::new();
        for i in 0..n_links {
            if let Some(ji) = joint_by_child[i] {
                let (clamped, ov) =
                    clamp_delta_to_joint_limits(deltas[i], rest_dirs[i], &rig.joints[ji]);
                deltas[i] = clamped;
                if ov > 1e-4 {
                    exceeds.push((ji, ov));
                }
            }
        }

        let mut world: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();
        for &i in &topo {
            let r_rest = rig.links[i].rest_world.rot;
            match parent_of[i] {
                None => {
                    world[i] = Transform {
                        pos: rest_local_pos[i] + moves[i],
                        rot: deltas[i].mul(r_rest).normalize(),
                        scale: rig.links[i].rest_world.scale,
                    };
                }
                Some(p) => {
                    let p_rest_rot = rig.links[p].rest_world.rot;
                    let local_pos =
                        rest_local_pos[i] + p_rest_rot.conjugate().rotate_vec3(moves[i]);
                    let w_pos = world[p].transform_point(local_pos);
                    let w_rot = world[p]
                        .rot
                        .mul(p_rest_rot.conjugate())
                        .mul(deltas[i])
                        .mul(r_rest)
                        .normalize();
                    world[i] = Transform {
                        pos: w_pos,
                        rot: w_rot,
                        scale: rig.links[i].rest_world.scale,
                    };
                }
            }
        }
        (world, exceeds)
    };
    let eval_base_fk = |t: f64| -> Vec<Transform> { eval_base_fk_with_exceed(t).0 };

    // Root travel over one loop (looped channels wrap, so this stays zero unless keys say otherwise)
    let root_idx = topo.first().copied().unwrap_or(0);
    let loop_travel = if looped {
        eval_base_fk(duration)[root_idx].pos - eval_base_fk(0.0)[root_idx].pos
    } else {
        Vec3::ZERO
    };

    let n_frames = clip.num_frames();
    let mut max_joint_exceed: Vec<f64> = vec![0.0; rig.joints.len()];
    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(n_frames),
            rotations: Vec::with_capacity(n_frames),
            scales: Vec::with_capacity(n_frames),
        })
        .collect();

    for &t in &clip.times {
        let (mut poses, exceeds) = eval_base_fk_with_exceed(t);
        for (ji, ov) in exceeds {
            max_joint_exceed[ji] = max_joint_exceed[ji].max(ov);
        }

        // Foot-lock windows: heel-toe roll + 2-bone leg IK
        for lock in &set.foot_locks {
            let f_idx = lock.foot_link.0;
            if f_idx >= n_links {
                continue;
            }
            let Some((w, k)) = window_weight(lock, t, duration, looped) else {
                continue;
            };
            let Some(shin_idx) = parent_of[f_idx] else {
                continue;
            };
            let Some(thigh_idx) = parent_of[shin_idx] else {
                continue;
            };
            let toes_opt = lock
                .toes_link
                .filter(|ti| ti.0 < n_links)
                .map(|ti| ti.0)
                .or_else(|| children_of[f_idx].first().copied());

            let fk0 = eval_base_fk(lock.from);
            let ankle0 = fk0[f_idx].pos;
            let foot_seg_local = rig.links[f_idx]
                .rest_world
                .inverse_rigid()
                .transform_point(rest_segs[f_idx].1);
            let ball0 = fk0[f_idx].transform_point(foot_seg_local);
            let toe_tip0 = toes_opt
                .map(|ti| {
                    let toe_seg_local = rig.links[ti]
                        .rest_world
                        .inverse_rigid()
                        .transform_point(rest_segs[ti].1);
                    fk0[ti].transform_point(toe_seg_local)
                })
                .unwrap_or(ball0);

            let fwd = Vec3::new(toe_tip0.x - ankle0.x, toe_tip0.y - ankle0.y, 0.0).normalize_or_zero();
            let fwd = if fwd.length_sq() > 0.5 { fwd } else { Vec3::X };
            // Z x fwd points left (+Y when fwd = +X): +deg around roll_axis tips the toe down (lifts the heel)
            let roll_axis = Vec3::Z.cross(fwd).normalize_or_zero();

            let rest_span = toes_opt
                .map(|ti| rest_segs[ti].1 - rest_segs[f_idx].0)
                .unwrap_or_else(|| rest_segs[f_idx].1 - rest_segs[f_idx].0);
            let rest_elev = elev_deg(rest_span);
            let p0 = elev_deg(toe_tip0 - ankle0) - rest_elev;
            let flat_q = Quat::from_axis_angle(roll_axis, p0.to_radians());

            let lay = |pt: Vec3| ankle0 + flat_q.rotate_vec3(pt - ankle0);
            let rest_ball_z = rest_segs[f_idx].1.z;
            let drop_z = lay(ball0).z - rest_ball_z;

            // In-place treadmill displacement or root-travel wrap shift
            let dt_stance = (t + k * duration) - lock.from;
            let shift = match set.in_place_speed_mps {
                Some(v) => -Vec3::X * (v * dt_stance) + loop_travel * k,
                None => loop_travel * k,
            };

            let off = Vec3::new(shift.x, shift.y, -drop_z + shift.z);
            let ankle_f = lay(ankle0) + off;
            let ball_f = lay(ball0) + off;
            let (h0_rest, h1_rest) = rest_segs[thigh_idx];
            let (s0_rest, s1_rest) = rest_segs[shin_idx];
            let l1 = (h1_rest - h0_rest).length();
            let l2 = (s1_rest - s0_rest).length();
            let leg_scale = (l1 + l2) / FOOT_LOCK_REF_LEG_M;
            let heel_back = lock.heel_m.unwrap_or(HEEL_BACK_M * leg_scale);
            let heel_f = lay(ankle0 - fwd * heel_back) + off;
            let foot_flat = flat_q.mul(fk0[f_idx].rot).normalize();
            let toes_flat = toes_opt.map(|ti| flat_q.mul(fk0[ti].rot).normalize());

            // Current keyed foot tilt (+ toe up, - toe down)
            let cur_tip = toes_opt
                .map(|ti| {
                    let toe_seg_local = rig.links[ti]
                        .rest_world
                        .inverse_rigid()
                        .transform_point(rest_segs[ti].1);
                    poses[ti].transform_point(toe_seg_local)
                })
                .unwrap_or_else(|| poses[f_idx].transform_point(foot_seg_local));
            let cur_tilt = elev_deg(cur_tip - poses[f_idx].pos) - rest_elev;

            let hip_w = poses[thigh_idx].pos;
            let reach = l1 + l2 - lock.margin_m.unwrap_or(REACH_MARGIN_M * leg_scale);

            let (foot_w, toes_w, ankle_target) = if cur_tilt > 1e-3 {
                // Heel-strike rocker: rock down about the heel
                let q = Quat::from_axis_angle(roll_axis, (-cur_tilt).to_radians());
                (
                    q.mul(foot_flat).normalize(),
                    toes_flat.map(|tf| q.mul(tf).normalize()),
                    heel_f + q.rotate_vec3(ankle_f - heel_f),
                )
            } else {
                // Flat -> push-off: keep ball and toes planted, lift the heel about the ball
                let ankle_rel = ankle_f - ball_f;
                let dist = |deg: f64| {
                    let q = Quat::from_axis_angle(roll_axis, deg.to_radians());
                    (ball_f + q.rotate_vec3(ankle_rel) - hip_w).length()
                };
                let need = if dist(0.0) <= reach {
                    0.0
                } else if dist(MAX_HEEL_LIFT_DEG) > reach {
                    MAX_HEEL_LIFT_DEG
                } else {
                    let (mut lo, mut hi) = (0.0, MAX_HEEL_LIFT_DEG);
                    for _ in 0..32 {
                        let m = 0.5 * (lo + hi);
                        if dist(m) > reach {
                            lo = m;
                        } else {
                            hi = m;
                        }
                    }
                    hi
                };
                let lift = need.max(-cur_tilt).min(MAX_HEEL_LIFT_DEG);
                let q = Quat::from_axis_angle(roll_axis, lift.to_radians());
                (
                    q.mul(foot_flat).normalize(),
                    toes_flat,
                    ball_f + q.rotate_vec3(ankle_rel),
                )
            };

            let pole = hip_w + lock.pole;
            let ik = solve_two_bone_ik(hip_w, l1, l2, ankle_target, pole);
            let thigh_rot = align_bone_rot(
                rig.links[thigh_idx].rest_world.rot,
                h1_rest - h0_rest,
                ik.mid - hip_w,
            );
            let shin_rot = align_bone_rot(
                rig.links[shin_idx].rest_world.rot,
                s1_rest - s0_rest,
                ik.end - ik.mid,
            );

            // Blend IK leg + locked foot/toes against the unlocked pose by `w`
            poses[thigh_idx].rot = poses[thigh_idx].rot.slerp(thigh_rot, w).normalize();
            poses[shin_idx].pos = poses[shin_idx].pos.lerp(ik.mid, w);
            poses[shin_idx].rot = poses[shin_idx].rot.slerp(shin_rot, w).normalize();
            poses[f_idx].pos = poses[f_idx].pos.lerp(ik.end, w);
            poses[f_idx].rot = poses[f_idx].rot.slerp(foot_w, w).normalize();

            if let (Some(ti), Some(tw)) = (toes_opt, toes_w) {
                let rel_toe = rig.links[f_idx]
                    .rest_world
                    .inverse_rigid()
                    .transform_point(rig.links[ti].rest_world.pos);
                let target_toe_pos =
                    Transform::from_pos_rot(poses[f_idx].pos, poses[f_idx].rot).transform_point(rel_toe);
                poses[ti].pos = poses[ti].pos.lerp(target_toe_pos, w);
                poses[ti].rot = poses[ti].rot.slerp(tw, w).normalize();
            }
        }

        for la in &set.look_ats {
            if la.link.0 < n_links {
                look_at_bone_pose(&mut poses[la.link.0], la.axis_local, la.target_world, la.weight);
            }
        }

        // Push the frame with hemisphere alignment
        for (tr, tf) in tracks.iter_mut().zip(poses.iter()) {
            let rot = if let Some(&prev) = tr.rotations.last() {
                tf.rot.normalize().align_hemisphere(prev)
            } else {
                tf.rot.normalize()
            };
            tr.positions.push(tf.pos);
            tr.rotations.push(rot);
            tr.scales.push(tf.scale);
        }
    }

    // Exact periodic loop seam
    if looped && n_frames >= 2 {
        for tr in &mut tracks {
            let last = n_frames - 1;
            tr.positions[last] = tr.positions[0];
            tr.rotations[last] = tr.rotations[0].align_hemisphere(tr.rotations[last - 1]);
        }
    }

    clip.link_tracks = tracks;

    for (ji, ov) in max_joint_exceed.into_iter().enumerate() {
        if ov > 1e-4 {
            clip.joint_limit_exceedances
                .push((rig.joints[ji].name.clone(), ov));
        }
    }
    apply_morph_keys_3d(&mut clip, set);
    clip
}

/// Sample the `keyframe(morph=)` keys of `set` at every frame of `clip` into `clip.morph_tracks`
/// (one track per target, replacing a track of the same name), with the same easing and loop wrap as
/// bone keys. Safe to call again after a stage re-times the clip.
pub fn apply_morph_keys_3d(clip: &mut Clip, set: &KeyframeSet3D) {
    let mut grouped: std::collections::BTreeMap<&str, Vec<(f64, f64, EaseMode)>> =
        std::collections::BTreeMap::new();
    for k in &set.keys {
        if let KeyframeChannel3D::Morph { target, weight } = &k.channel {
            grouped.entry(target.as_str()).or_default().push((k.time, *weight, k.ease));
        }
    }
    if grouped.is_empty() || clip.times.is_empty() {
        return;
    }
    for e in &set.unknown_eases {
        if !clip.unknown_eases.contains(e) {
            clip.unknown_eases.push(e.clone());
        }
    }
    let n_frames = clip.times.len();
    for (target, mut ch) in grouped {
        ch.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut weights: Vec<f32> = clip
            .times
            .iter()
            .map(|&t| sample_channel(&ch, t, clip.duration, clip.looped, 0.0, |a, b, u| a + (b - a) * u) as f32)
            .collect();
        // Exact periodic loop seam
        if clip.looped && n_frames >= 2 {
            weights[n_frames - 1] = weights[0];
        }
        if let Some(tr) = clip.morph_tracks.iter_mut().find(|tr| tr.target_name == target) {
            tr.weights = weights;
        } else {
            clip.morph_tracks.push(MorphTrack {
                target_name: target.to_string(),
                weights,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_test_humanoid() -> RigGraph {
        let mut rig = RigGraph::new("test");
        let v = Vec3::new;
        let hips = rig.add_bone_world("hips", None, v(0.0, 0.0, 0.84), v(0.0, 0.0, 1.02), None);
        let spine = rig.add_bone_world("spine", Some(hips), v(0.0, 0.0, 1.02), v(0.0, 0.0, 1.20), None);
        let chest = rig.add_bone_world("chest", Some(spine), v(0.0, 0.0, 1.20), v(0.0, 0.0, 1.38), None);
        let uchest = rig.add_bone_world("upper_chest", Some(chest), v(0.0, 0.0, 1.38), v(0.0, 0.0, 1.50), None);
        for (s, y) in [("L", 1.0), ("R", -1.0)] {
            let sh = rig.add_bone_world(&format!("shoulder_{s}"), Some(uchest), v(0.0, 0.06 * y, 1.44), v(0.0, 0.20 * y, 1.42), None);
            rig.add_bone_world(&format!("upper_arm_{s}"), Some(sh), v(0.0, 0.20 * y, 1.42), v(0.0, 0.48 * y, 1.42), None);
            let th = rig.add_bone_world(&format!("thigh_{s}"), Some(hips), v(0.0, 0.12 * y, 0.84), v(0.05, 0.12 * y, 0.45), None);
            let sn = rig.add_bone_world(&format!("shin_{s}"), Some(th), v(0.05, 0.12 * y, 0.45), v(0.0, 0.12 * y, 0.07), None);
            let ft = rig.add_bone_world(&format!("foot_{s}"), Some(sn), v(0.0, 0.12 * y, 0.07), v(0.11, 0.12 * y, 0.025), None);
            rig.add_bone_world(&format!("toe_{s}"), Some(ft), v(0.11, 0.12 * y, 0.025), v(0.18, 0.12 * y, 0.02), None);
        }
        rig
    }

    fn bone_key(time: f64, link: LinkId, rot: Option<Vec3>, twist: Option<f64>, ease: EaseMode) -> Keyframe3DSpec {
        Keyframe3DSpec {
            time,
            channel: KeyframeChannel3D::Bone {
                link,
                rot_deg: rot,
                twist_deg: twist,
                offset_m: None,
            },
            ease,
        }
    }

    #[test]
    fn world_aligned_arm_drop_and_mirror_both_lower_toward_minus_z() {
        let rig = make_test_humanoid();
        let l_ua = rig.link_id("upper_arm_L").unwrap();
        let r_ua = rig.link_id("upper_arm_R").unwrap();
        let mut set = KeyframeSet3D {
            keys: vec![bone_key(0.0, l_ua, Some(Vec3::new(-45.0, 0.0, 0.0)), None, EaseMode::Linear)],
            ..KeyframeSet3D::default()
        };
        mirror_keyframes_3d(&rig, &mut set, Side::Left, 0.0, 1.0, false);
        let clip = generate_keyframe_clip_3d(&rig, "drop", 0.5, 10.0, false, &set);
        // Rest bones point +Z locally: both world tails drop symmetrically in Z
        let l_dir = clip.link_tracks[l_ua.0].rotations[0].rotate_vec3(Vec3::Z);
        let r_dir = clip.link_tracks[r_ua.0].rotations[0].rotate_vec3(Vec3::Z);
        assert!((l_dir.z + std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-4, "l_dir={l_dir:?}");
        assert!((r_dir.z + std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-4, "r_dir={r_dir:?}");
        assert!((l_dir.y + r_dir.y).abs() < 1e-9, "mirror must flip Y: {l_dir:?} {r_dir:?}");
    }

    #[test]
    fn mirror_shifts_phase_and_wraps_loop_keys_and_foot_locks() {
        let rig = make_test_humanoid();
        let th_l = rig.link_id("thigh_L").unwrap();
        let th_r = rig.link_id("thigh_R").unwrap();
        let ft_l = rig.link_id("foot_L").unwrap();
        let mut set = KeyframeSet3D {
            keys: vec![
                bone_key(0.0, th_l, Some(Vec3::new(0.0, 10.0, 0.0)), None, EaseMode::Linear),
                bone_key(0.5, th_l, Some(Vec3::new(0.0, -10.0, 0.0)), None, EaseMode::Linear),
            ],
            foot_locks: vec![FootLockWindow3D {
                foot_link: ft_l,
                toes_link: None,
                from: 0.6,
                to: 0.9,
                fade: 0.05,
                pole: DEFAULT_KNEE_POLE,
                heel_m: None,
                margin_m: None,
            }],
            ..KeyframeSet3D::default()
        };
        mirror_keyframes_3d(&rig, &mut set, Side::Left, 0.5, 1.0, true);
        let r_times: Vec<f64> = set
            .keys
            .iter()
            .filter_map(|k| match k.channel {
                KeyframeChannel3D::Bone { link, .. } if link == th_r => Some(k.time),
                _ => None,
            })
            .collect();
        // 0.0 -> 0.5, 0.5 -> 0.0 (wrapped) plus the seam copy at 1.0
        assert_eq!(r_times, vec![0.5, 0.0, 1.0]);
        let lock_r = set.foot_locks.last().unwrap();
        assert_eq!(rig.links[lock_r.foot_link.0].name, "foot_R");
        assert!((lock_r.from - 0.1).abs() < 1e-12 && (lock_r.to - 0.4).abs() < 1e-12);
    }

    #[test]
    fn spread_distributes_spine_yaw_and_foot_lock_keeps_ball_grounded() {
        let rig = make_test_humanoid();
        let spine = rig.link_id("spine").unwrap();
        let chest = rig.link_id("chest").unwrap();
        let uchest = rig.link_id("upper_chest").unwrap();
        let l_foot = rig.link_id("foot_L").unwrap();
        let l_thigh = rig.link_id("thigh_L").unwrap();
        let l_toes = rig.link_id("toe_L").unwrap();
        let y = |d: f64| Some(Vec3::new(0.0, d, 0.0));
        let set = KeyframeSet3D {
            keys: vec![
                bone_key(0.0, spine, Some(Vec3::new(0.0, 0.0, 12.0)), None, EaseMode::Linear),
                bone_key(0.0, l_thigh, y(-20.0), None, EaseMode::Linear),
                bone_key(0.0, l_foot, y(-15.0), None, EaseMode::Linear),
                bone_key(0.5, l_thigh, y(12.0), None, EaseMode::Smoothstep),
                bone_key(0.5, l_foot, y(20.0), None, EaseMode::Smoothstep),
            ],
            foot_locks: vec![FootLockWindow3D {
                foot_link: l_foot,
                toes_link: Some(l_toes),
                from: 0.0,
                to: 0.5,
                fade: 0.05,
                pole: DEFAULT_KNEE_POLE,
                heel_m: None,
                margin_m: None,
            }],
            look_ats: Vec::new(),
            rotation_constraints: vec![RotationConstraint3D::Spread {
                links: vec![spine, chest, uchest],
            }],
            in_place_speed_mps: Some(0.6),
            unknown_eases: Vec::new(),
        };
        let clip = generate_keyframe_clip_3d(&rig, "lock_test", 1.0, 20.0, false, &set);
        assert_eq!(clip.declared_speed_mps, Some(0.6));
        // Spread: 4 deg per link, accumulated 4 / 8 / 12 deg in world space
        let ang = |l: LinkId| {
            clip.link_tracks[l.0].rotations[0]
                .angle_between(rig.links[l.0].rest_world.rot)
                .to_degrees()
        };
        assert!((ang(spine) - 4.0).abs() < 0.2, "spine {}", ang(spine));
        assert!((ang(chest) - 8.0).abs() < 0.2, "chest {}", ang(chest));
        assert!((ang(uchest) - 12.0).abs() < 0.2, "upper_chest {}", ang(uchest));

        // Locked ball travels backward at ~-0.6 m/s on the ground
        let foot_seg_loc = rig.links[l_foot.0]
            .rest_world
            .inverse_rigid()
            .transform_point(rig.bone_segment_world(l_foot).1);
        let ball = |f: usize| {
            Transform::from_pos_rot(
                clip.link_tracks[l_foot.0].positions[f],
                clip.link_tracks[l_foot.0].rotations[f],
            )
            .transform_point(foot_seg_loc)
        };
        let (ball_a, ball_b) = (ball(5), ball(6));
        let vx = (ball_b.x - ball_a.x) / 0.05;
        assert!((vx + 0.6).abs() < 0.08, "expected ball vx ~ -0.6, got {vx}");
        assert!((ball_a.z - 0.025).abs() < 0.015, "ball_a.z={}", ball_a.z);
    }

    #[test]
    fn axial_twist_mirrors_cleanly_and_limits_clamp_with_exceedance() {
        let mut rig = make_test_humanoid();
        let l_ua = rig.link_id("upper_arm_L").unwrap();
        let r_ua = rig.link_id("upper_arm_R").unwrap();
        for lid in [l_ua, r_ua] {
            if let Some(j) = rig.joints.iter_mut().find(|j| j.child == lid && !j.is_loop_closure) {
                j.kind = JointKind::Ball {
                    swing_limit: Some(100.0_f64.to_radians()),
                    twist_limit: Some((-30.0_f64.to_radians(), 30.0_f64.to_radians())),
                };
            }
        }
        let mut set = KeyframeSet3D {
            // twist 50 deg exceeds the +30 deg limit by 20 deg
            keys: vec![bone_key(0.0, l_ua, Some(Vec3::new(-30.0, 0.0, 0.0)), Some(50.0), EaseMode::Linear)],
            ..KeyframeSet3D::default()
        };
        mirror_keyframes_3d(&rig, &mut set, Side::Left, 0.0, 1.0, false);
        assert_eq!(set.keys.len(), 2);
        let KeyframeChannel3D::Bone { twist_deg, .. } = set.keys[1].channel else {
            panic!("expected a bone key");
        };
        assert_eq!(twist_deg, Some(-50.0));

        let clip = generate_keyframe_clip_3d(&rig, "twist_clamp", 0.5, 10.0, false, &set);
        assert_eq!(clip.joint_limit_exceedances.len(), 2);
        for (_, ov) in &clip.joint_limit_exceedances {
            assert!((ov.to_degrees() - 20.0).abs() < 1.0, "ov_deg={}", ov.to_degrees());
        }
    }

    #[test]
    fn look_at_bone_in_solve_equals_post_pass_on_finished_clip() {
        let rig = make_test_humanoid();
        let uchest = rig.link_id("upper_chest").unwrap();
        let spine = rig.link_id("spine").unwrap();
        let keys = vec![
            bone_key(0.0, spine, Some(Vec3::new(0.0, 5.0, -10.0)), None, EaseMode::Linear),
            bone_key(0.6, spine, Some(Vec3::new(0.0, -5.0, 10.0)), None, EaseMode::Smoothstep),
        ];
        let target = Vec3::new(1.0, 0.5, 1.8);
        // Bones from add_bone_world run along local +Z
        let la = LookAtBone3D {
            link: uchest,
            target_world: target,
            weight: 0.7,
            axis_local: Vec3::Z,
        };
        let in_solve = KeyframeSet3D {
            keys: keys.clone(),
            look_ats: vec![la.clone()],
            ..KeyframeSet3D::default()
        };
        let a = generate_keyframe_clip_3d(&rig, "a", 1.2, 10.0, true, &in_solve);
        let mut b = generate_keyframe_clip_3d(
            &rig,
            "b",
            1.2,
            10.0,
            true,
            &KeyframeSet3D {
                keys,
                ..KeyframeSet3D::default()
            },
        );
        apply_look_at_bone_3d(&mut b, &la);
        for (qa, qb) in a.link_tracks[uchest.0].rotations.iter().zip(&b.link_tracks[uchest.0].rotations) {
            assert!(qa.angle_between(*qb) < 1e-9);
        }
        // The aimed shaft points closer to the target than the unaimed one
        let (s0, s1) = rig.bone_segment_world(uchest);
        let shaft = rig.links[uchest.0].rest_world.rot.conjugate().rotate_vec3(s1 - s0);
        let dir = a.link_tracks[uchest.0].rotations[0].rotate_vec3(shaft).normalize_or_zero();
        let to_t = (target - a.link_tracks[uchest.0].positions[0]).normalize_or_zero();
        assert!(dir.dot(to_t) > 0.9, "dot={}", dir.dot(to_t));
    }
}
