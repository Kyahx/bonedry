use crate::procedural::EaseMode;
use bonedry_core::{
    Clip, Joint, JointKind, LinkId, LinkTrack, MorphTrack, Quat, RigGraph, Transform, Vec3,
};
use bonedry_solve::solve_two_bone_ik;
use std::f64::consts::PI;

/// Keyframe on a single bone at `time_s`, expressed in world-aligned Z-up axes (`+X` forward,
/// `+Y` left, `+Z` up) relative to the character's rest pose.
#[derive(Debug, Clone)]
pub struct KeyframeSpec {
    pub time_s: f64,
    pub link: LinkId,
    /// Euler angles `(rx, ry, rz)` in degrees (`Qz(rz) * Qy(ry) * Qx(rx)`).
    pub rot_deg: Option<Vec3>,
    /// Axial rotation in degrees around the bone's own rest head->tail shaft, applied before `rot_deg`.
    pub twist_deg: Option<f64>,
    /// Translation offset `(mx, my, mz)` in meters.
    pub move_m: Option<Vec3>,
    pub ease: EaseMode,
}

/// Pin a foot (`foot_link`) to the floor over `[t0, t1]` with smooth release over `fade` seconds.
/// Automatically performs heel-strike -> foot-flat -> ball-pivot heel-lift roll with 2-bone leg IK.
#[derive(Debug, Clone)]
pub struct FootPinSpec {
    pub foot_link: LinkId,
    pub toes_link: Option<LinkId>,
    pub t0: f64,
    pub t1: f64,
    pub fade: f64,
}

/// Anatomical joint coupling rules applied to keyed bone deltas before FK/IK.
#[derive(Debug, Clone)]
pub enum CouplingRule {
    /// Distribute total chain rotation evenly across `links` (e.g. `spine -> chest -> upperChest`).
    Spread { links: Vec<LinkId> },
    /// Transfer `ratio` of `child`'s rotation onto `parent` (e.g. scapulohumeral rhythm).
    Share {
        child: LinkId,
        parent: LinkId,
        ratio: f64,
    },
    /// Add `ratio` of `of`'s rotation onto `bone` (e.g. finger DIP following PIP).
    Follow {
        bone: LinkId,
        of: LinkId,
        ratio: f64,
    },
}

/// Rotate `link` so its bone segment aims toward `target_world`.
#[derive(Debug, Clone)]
pub struct AimRule {
    pub link: LinkId,
    pub target_world: Vec3,
    pub weight: f64,
}

/// Keyframe on a named morph target (`target`) scalar weight `[0, 1]` at `time_s`.
#[derive(Debug, Clone)]
pub struct MorphKeySpec {
    pub time_s: f64,
    pub target: String,
    pub weight: f64,
    pub ease: EaseMode,
}

/// Specification for a multi-keyframe, pinned-foot character animation clip.
#[derive(Debug, Clone)]
pub struct KeyframeClipSpec {
    pub name: String,
    pub duration: f64,
    pub fps: f64,
    pub looped: bool,
    /// If `Some(v)`, planted pins glide backward along `-X` at `v` m/s for in-place game loops.
    pub in_place_speed_mps: Option<f64>,
    pub keys: Vec<KeyframeSpec>,
    pub pins: Vec<FootPinSpec>,
    pub couplings: Vec<CouplingRule>,
    pub aims: Vec<AimRule>,
    pub morph_keys: Vec<MorphKeySpec>,
}

/// Mirror keys and foot pins from `from_prefix` (or `_L`/`_R` suffix) onto the opposite side,
/// flipping rotations/translations across the XZ symmetry plane (`Y -> -Y`) and shifting phase by
/// `shift_frac * duration`.
#[allow(clippy::too_many_arguments)]
pub fn mirror_side_keys(
    rig: &RigGraph,
    keys: &mut Vec<KeyframeSpec>,
    pins: &mut Vec<FootPinSpec>,
    from_prefix: &str,
    to_prefix: &str,
    shift_frac: f64,
    duration: f64,
    looped: bool,
) {
    let shift = shift_frac * duration;
    let map_name = |name: &str| -> Option<LinkId> {
        let swapped = if let Some(rest) = name.strip_prefix(from_prefix) {
            format!("{to_prefix}{rest}")
        } else {
            let rest = name.strip_suffix(from_prefix)?;
            format!("{rest}{to_prefix}")
        };
        rig.link_id(&swapped)
    };
    let wrap_t = |t: f64| -> f64 {
        let mut tt = t + shift;
        if looped && duration > 1e-9 {
            tt = tt.rem_euclid(duration);
        }
        tt
    };

    let orig_keys = keys.clone();
    for k in &orig_keys {
        let Some(dst) = map_name(&rig.links[k.link.0].name) else {
            continue;
        };
        let rot = k.rot_deg.map(|r| Vec3::new(-r.x, r.y, -r.z));
        let twist = k.twist_deg.map(|t| -t);
        let mov = k.move_m.map(|m| Vec3::new(m.x, -m.y, m.z));
        keys.push(KeyframeSpec {
            time_s: wrap_t(k.time_s),
            link: dst,
            rot_deg: rot,
            twist_deg: twist,
            move_m: mov,
            ease: k.ease,
        });
        // Keep seamless loop endpoints when wrapping lands at t == 0
        if looped && wrap_t(k.time_s).abs() < 1e-6 && duration > 1e-9 {
            keys.push(KeyframeSpec {
                time_s: duration,
                link: dst,
                rot_deg: rot,
                twist_deg: twist,
                move_m: mov,
                ease: k.ease,
            });
        }
    }

    let orig_pins = pins.clone();
    for p in &orig_pins {
        let Some(dst_foot) = map_name(&rig.links[p.foot_link.0].name) else {
            continue;
        };
        let dst_toes = p
            .toes_link
            .and_then(|ti| map_name(&rig.links[ti.0].name));
        let t0 = wrap_t(p.t0);
        // Keep monotonic [t0, t0 + span] so pin_weight cycle wrapping handles wraparound cleanly
        pins.push(FootPinSpec {
            foot_link: dst_foot,
            toes_link: dst_toes,
            t0,
            t1: t0 + (p.t1 - p.t0).max(0.0),
            fade: p.fade,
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

fn quat_to_euler_xyz(q: Quat) -> (f64, f64, f64) {
    let m = q.normalize().to_mat3();
    let sy = -m.get(2, 0);
    if sy.abs() < 0.99999 {
        let ry = sy.clamp(-1.0, 1.0).asin();
        let rx = m.get(2, 1).atan2(m.get(2, 2));
        let rz = m.get(1, 0).atan2(m.get(0, 0));
        (rx, ry, rz)
    } else {
        let ry = sy.signum() * (PI * 0.5);
        let rz = (-m.get(0, 1)).atan2(m.get(1, 1));
        (0.0, ry, rz)
    }
}

fn clamp_delta_to_joint_limits(delta: Quat, bone_axis_world: Vec3, joint: &Joint) -> (Quat, f64) {
    let mut q = delta.normalize();
    let mut max_exceed = 0.0f64;

    if let Some([rx_lim, ry_lim, rz_lim]) = joint.euler_limits_rad {
        let (ex, ey, ez) = quat_to_euler_xyz(q);
        let clamp_axis = |v: f64, (lo, hi): (f64, f64)| -> (f64, f64) {
            if v < lo {
                (lo, lo - v)
            } else if v > hi {
                (hi, v - hi)
            } else {
                (v, 0.0)
            }
        };
        let (cx, ox) = clamp_axis(ex, rx_lim);
        let (cy, oy) = clamp_axis(ey, ry_lim);
        let (cz, oz) = clamp_axis(ez, rz_lim);
        let o = ox.max(oy).max(oz);
        if o > 1e-6 {
            max_exceed = max_exceed.max(o);
            q = Quat::from_euler_xyz(cx, cy, cz);
        }
    }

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

fn sample_rot_channel(ch: &[(f64, Quat, EaseMode)], t: f64, duration: f64, looped: bool) -> Quat {
    if ch.is_empty() {
        return Quat::IDENTITY;
    }
    if ch.len() == 1 {
        return ch[0].1;
    }
    let t_q = if looped && duration > 1e-9 {
        t.rem_euclid(duration)
    } else {
        t.clamp(0.0, duration)
    };

    // Find bracketing keys
    for w in ch.windows(2) {
        let (t0, q0, _) = w[0];
        let (t1, q1, ease1) = w[1];
        if t_q >= t0 - 1e-9 && t_q <= t1 + 1e-9 {
            let span = (t1 - t0).max(1e-9);
            let u = ((t_q - t0) / span).clamp(0.0, 1.0);
            return q0.slerp(q1, ease1.eval(u));
        }
    }

    if looped && duration > 1e-9 {
        let (t_last, q_last, _) = *ch.last().unwrap();
        let (t_first, q_first, ease_first) = ch[0];
        let span = (duration - t_last + t_first).max(1e-9);
        let dt = if t_q >= t_last {
            t_q - t_last
        } else {
            duration - t_last + t_q
        };
        let u = (dt / span).clamp(0.0, 1.0);
        return q_last.slerp(q_first, ease_first.eval(u));
    }

    if t_q < ch[0].0 {
        ch[0].1
    } else {
        ch.last().unwrap().1
    }
}

fn sample_mov_channel(ch: &[(f64, Vec3, EaseMode)], t: f64, duration: f64, looped: bool) -> Vec3 {
    if ch.is_empty() {
        return Vec3::ZERO;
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
            return v0.lerp(v1, ease1.eval(u));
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
        return v_last.lerp(v_first, ease_first.eval(u));
    }
    if t_q < ch[0].0 {
        ch[0].1
    } else {
        ch.last().unwrap().1
    }
}

fn sample_scalar_channel(ch: &[(f64, f64, EaseMode)], t: f64, duration: f64, looped: bool) -> f64 {
    if ch.is_empty() {
        return 0.0;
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
            return v0 + (v1 - v0) * ease1.eval(u);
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
        return v_last + (v_first - v_last) * ease_first.eval(u);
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

fn pin_weight(p: &FootPinSpec, t: f64, duration: f64, looped: bool) -> Option<(f64, f64)> {
    let mut best: Option<(f64, f64)> = None;
    let cycles: &[f64] = if looped { &[-1.0, 0.0, 1.0] } else { &[0.0] };
    for &k in cycles {
        let tt = t + k * duration;
        let w = if tt >= p.t0 - 1e-9 && tt <= p.t1 + 1e-9 {
            1.0
        } else if p.fade > 1e-9 && tt > p.t1 && tt < p.t1 + p.fade {
            1.0 - smoothstep01((tt - p.t1) / p.fade)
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

/// Evaluate a multi-keyframe acting clip with anatomical coupling, foot-pin heel-toe roll,
/// and eye/head aim targets.
pub fn generate_keyframed_clip(rig: &RigGraph, spec: &KeyframeClipSpec) -> Clip {
    let n_links = rig.links.len();
    let mut clip = Clip::new(&spec.name, spec.duration, spec.fps, spec.looped);
    clip.declared_speed_mps = spec.in_place_speed_mps;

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
            if d.length_sq() > 0.5 { d } else { Vec3::Z }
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

    // Organize channels per link sorted by time
    let mut rot_ch: Vec<Vec<(f64, Quat, EaseMode)>> = vec![Vec::new(); n_links];
    let mut mov_ch: Vec<Vec<(f64, Vec3, EaseMode)>> = vec![Vec::new(); n_links];
    for k in &spec.keys {
        if k.link.0 >= n_links {
            continue;
        }
        if k.rot_deg.is_some() || k.twist_deg.is_some() {
            let q_rot = k.rot_deg.map(euler_deg_to_quat).unwrap_or(Quat::IDENTITY);
            let q_tw = k
                .twist_deg
                .map(|d| Quat::from_axis_angle(rest_dirs[k.link.0], d.to_radians()))
                .unwrap_or(Quat::IDENTITY);
            rot_ch[k.link.0].push((k.time_s, q_rot.mul(q_tw).normalize(), k.ease));
        }
        if let Some(m) = k.move_m {
            mov_ch[k.link.0].push((k.time_s, m, k.ease));
        }
    }
    for ch in &mut rot_ch {
        ch.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Align adjacent key quaternions to shortest path
        for i in 1..ch.len() {
            ch[i].1 = ch[i].1.align_hemisphere(ch[i - 1].1);
        }
    }
    for ch in &mut mov_ch {
        ch.sort_by(|a, b| a.0.total_cmp(&b.0));
    }

    // Helper: evaluate base FK world poses at any time `t` (clamped to joint limits)
    let eval_base_fk_with_exceed = |t: f64| -> (Vec<Transform>, Vec<(usize, f64)>) {
        let mut deltas: Vec<Quat> = (0..n_links)
            .map(|i| sample_rot_channel(&rot_ch[i], t, spec.duration, spec.looped))
            .collect();
        let moves: Vec<Vec3> = (0..n_links)
            .map(|i| sample_mov_channel(&mov_ch[i], t, spec.duration, spec.looped))
            .collect();

        for rule in &spec.couplings {
            match rule {
                CouplingRule::Spread { links } if !links.is_empty() => {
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
                CouplingRule::Follow { bone, of, ratio }
                    if bone.0 < n_links && of.0 < n_links =>
                {
                    let add = quat_pow(deltas[of.0], *ratio);
                    deltas[bone.0] = deltas[bone.0].mul(add).normalize();
                }
                CouplingRule::Share {
                    child,
                    parent,
                    ratio,
                } if child.0 < n_links && parent.0 < n_links => {
                    let part = quat_pow(deltas[child.0], *ratio);
                    deltas[parent.0] = deltas[parent.0].mul(part).normalize();
                    deltas[child.0] = part.conjugate().mul(deltas[child.0]).normalize();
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

    // Precompute root travel over one loop if root moves across clip
    let root_idx = topo.first().copied().unwrap_or(0);
    let loop_travel = if spec.looped {
        let p_end = eval_base_fk(spec.duration)[root_idx].pos;
        let p_start = eval_base_fk(0.0)[root_idx].pos;
        p_end - p_start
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

        // Apply foot pins with heel-toe roll & 2-bone leg IK
        for pin in &spec.pins {
            let f_idx = pin.foot_link.0;
            if f_idx >= n_links {
                continue;
            }
            let Some((w, k)) = pin_weight(pin, t, spec.duration, spec.looped) else {
                continue;
            };
            let Some(shin_idx) = parent_of[f_idx] else {
                continue;
            };
            let Some(thigh_idx) = parent_of[shin_idx] else {
                continue;
            };
            let toes_opt = pin
                .toes_link
                .filter(|ti| ti.0 < n_links)
                .map(|ti| ti.0)
                .or_else(|| children_of[f_idx].first().copied());

            let fk0 = eval_base_fk(pin.t0);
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

            let fwd = Vec3::new(toe_tip0.x - ankle0.x, toe_tip0.y - ankle0.y, 0.0)
                .normalize_or_zero();
            let fwd = if fwd.length_sq() > 0.5 { fwd } else { Vec3::X };
            // Z x fwd points left (+Y when fwd = +X): +deg around roll_axis tips toe down (lifts heel)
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
            let dt_stance = (t + k * spec.duration) - pin.t0;
            let shift = match spec.in_place_speed_mps {
                Some(v) => -Vec3::X * (v * dt_stance) + loop_travel * k,
                None => loop_travel * k,
            };

            let off = Vec3::new(shift.x, shift.y, -drop_z + shift.z);
            let ankle_f = lay(ankle0) + off;
            let ball_f = lay(ball0) + off;
            let heel_f = lay(ankle0 - fwd * 0.035) + off;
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

            let (h0_rest, h1_rest) = rest_segs[thigh_idx];
            let (s0_rest, s1_rest) = rest_segs[shin_idx];
            let l1 = (h1_rest - h0_rest).length();
            let l2 = (s1_rest - s0_rest).length();
            let hip_w = poses[thigh_idx].pos;
            let reach = l1 + l2 - 0.002;

            let (foot_w, toes_w, ankle_target) = if cur_tilt > 1e-3 {
                // Heel-strike rocker: rock down about the heel
                let q = Quat::from_axis_angle(roll_axis, (-cur_tilt).to_radians());
                (
                    q.mul(foot_flat).normalize(),
                    toes_flat.map(|tf| q.mul(tf).normalize()),
                    heel_f + q.rotate_vec3(ankle_f - heel_f),
                )
            } else {
                // Flat -> push-off: keep ball & toes planted, lift heel about ball
                let ankle_rel = ankle_f - ball_f;
                let dist = |deg: f64| {
                    let q = Quat::from_axis_angle(roll_axis, deg.to_radians());
                    (ball_f + q.rotate_vec3(ankle_rel) - hip_w).length()
                };
                let need = if dist(0.0) <= reach {
                    0.0
                } else if dist(65.0) > reach {
                    65.0
                } else {
                    let (mut lo, mut hi) = (0.0, 65.0);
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
                let lift = need.max(-cur_tilt).min(65.0);
                let q = Quat::from_axis_angle(roll_axis, lift.to_radians());
                (
                    q.mul(foot_flat).normalize(),
                    toes_flat,
                    ball_f + q.rotate_vec3(ankle_rel),
                )
            };

            let pole = hip_w + Vec3::new(0.6, 0.0, -0.1);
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

            // Blend IK leg + pinned foot/toes against unpinned pose by `w`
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
                let target_toe_pos = Transform::from_pos_rot(poses[f_idx].pos, poses[f_idx].rot)
                    .transform_point(rel_toe);
                poses[ti].pos = poses[ti].pos.lerp(target_toe_pos, w);
                poses[ti].rot = poses[ti].rot.slerp(tw, w).normalize();
            }
        }

        // Apply aim targets
        for aim in &spec.aims {
            if aim.link.0 >= n_links {
                continue;
            }
            let (s0, s1) = rest_segs[aim.link.0];
            let cur_dir = poses[aim.link.0]
                .rot
                .rotate_vec3(
                    rig.links[aim.link.0]
                        .rest_world
                        .rot
                        .conjugate()
                        .rotate_vec3(s1 - s0),
                )
                .normalize_or_zero();
            let tgt_dir = (aim.target_world - poses[aim.link.0].pos).normalize_or_zero();
            if cur_dir.length_sq() > 0.5 && tgt_dir.length_sq() > 0.5 {
                let dq = Quat::from_rotation_arc(cur_dir, tgt_dir);
                let target_rot = dq.mul(poses[aim.link.0].rot).normalize();
                poses[aim.link.0].rot = poses[aim.link.0]
                    .rot
                    .slerp(target_rot, aim.weight.clamp(0.0, 1.0))
                    .normalize();
            }
        }

        // Push frame with hemisphere alignment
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

    // Preserve exact periodic loop seam when looped
    if spec.looped && n_frames >= 2 {
        for tr in &mut tracks {
            let last = n_frames - 1;
            tr.positions[last] = tr.positions[0];
            tr.rotations[last] = tr.rotations[0].align_hemisphere(tr.rotations[last - 1]);
        }
    }

    clip.link_tracks = tracks;

    // Sample any keyed facial/shape morph tracks onto `clip.morph_tracks`
    if !spec.morph_keys.is_empty() {
        let mut grouped: std::collections::BTreeMap<String, Vec<(f64, f64, EaseMode)>> =
            std::collections::BTreeMap::new();
        for mk in &spec.morph_keys {
            grouped
                .entry(mk.target.clone())
                .or_default()
                .push((mk.time_s, mk.weight, mk.ease));
        }
        for (target_name, mut ch) in grouped {
            ch.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut weights: Vec<f32> = clip
                .times
                .iter()
                .map(|&t| {
                    let v = sample_scalar_channel(&ch, t, spec.duration, spec.looped);
                    v.clamp(0.0, 2.0) as f32
                })
                .collect();
            if spec.looped && n_frames >= 2 {
                weights[n_frames - 1] = weights[0];
            }
            clip.morph_tracks.push(MorphTrack {
                target_name,
                weights,
            });
        }
    }

    for (ji, ov) in max_joint_exceed.into_iter().enumerate() {
        if ov > 1e-4 {
            clip.joint_limit_exceedances
                .push((rig.joints[ji].name.clone(), ov));
        }
    }
    let _ = PI;
    clip
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_test_humanoid() -> RigGraph {
        let mut rig = RigGraph::new("test");
        let hips = rig.add_bone_world("hips", None, Vec3::new(0.0, 0.0, 0.84), Vec3::new(0.0, 0.0, 1.02), None);
        let spine = rig.add_bone_world("spine", Some(hips), Vec3::new(0.0, 0.0, 1.02), Vec3::new(0.0, 0.0, 1.20), None);
        let chest = rig.add_bone_world("chest", Some(spine), Vec3::new(0.0, 0.0, 1.20), Vec3::new(0.0, 0.0, 1.38), None);
        let uchest = rig.add_bone_world("upperChest", Some(chest), Vec3::new(0.0, 0.0, 1.38), Vec3::new(0.0, 0.0, 1.50), None);

        let l_sh = rig.add_bone_world("leftShoulder", Some(uchest), Vec3::new(0.0, 0.06, 1.44), Vec3::new(0.0, 0.20, 1.42), None);
        let _l_ua = rig.add_bone_world("leftUpperArm", Some(l_sh), Vec3::new(0.0, 0.20, 1.42), Vec3::new(0.0, 0.48, 1.42), None);
        let r_sh = rig.add_bone_world("rightShoulder", Some(uchest), Vec3::new(0.0, -0.06, 1.44), Vec3::new(0.0, -0.20, 1.42), None);
        let _r_ua = rig.add_bone_world("rightUpperArm", Some(r_sh), Vec3::new(0.0, -0.20, 1.42), Vec3::new(0.0, -0.48, 1.42), None);

        let l_hip = rig.add_bone_world("leftUpperLeg", Some(hips), Vec3::new(0.0, 0.12, 0.84), Vec3::new(0.05, 0.12, 0.45), None);
        let l_shin = rig.add_bone_world("leftLowerLeg", Some(l_hip), Vec3::new(0.05, 0.12, 0.45), Vec3::new(0.0, 0.12, 0.07), None);
        let l_foot = rig.add_bone_world("leftFoot", Some(l_shin), Vec3::new(0.0, 0.12, 0.07), Vec3::new(0.11, 0.12, 0.025), None);
        let _l_toes = rig.add_bone_world("leftToes", Some(l_foot), Vec3::new(0.11, 0.12, 0.025), Vec3::new(0.18, 0.12, 0.02), None);

        let r_hip = rig.add_bone_world("rightUpperLeg", Some(hips), Vec3::new(0.0, -0.12, 0.84), Vec3::new(0.05, -0.12, 0.45), None);
        let r_shin = rig.add_bone_world("rightLowerLeg", Some(r_hip), Vec3::new(0.05, -0.12, 0.45), Vec3::new(0.0, -0.12, 0.07), None);
        let r_foot = rig.add_bone_world("rightFoot", Some(r_shin), Vec3::new(0.0, -0.12, 0.07), Vec3::new(0.11, -0.12, 0.025), None);
        let _r_toes = rig.add_bone_world("rightToes", Some(r_foot), Vec3::new(0.11, -0.12, 0.025), Vec3::new(0.18, -0.12, 0.02), None);

        rig
    }

    #[test]
    fn world_aligned_arm_drop_and_mirror_both_lower_toward_minus_z() {
        let rig = make_test_humanoid();
        let l_ua = rig.link_id("leftUpperArm").unwrap();
        let r_ua = rig.link_id("rightUpperArm").unwrap();
        let mut keys = vec![KeyframeSpec {
            time_s: 0.0,
            link: l_ua,
            rot_deg: Some(Vec3::new(-45.0, 0.0, 0.0)),
            twist_deg: None,
            move_m: None,
            ease: EaseMode::Linear,
        }];
        let mut pins = Vec::new();
        mirror_side_keys(&rig, &mut keys, &mut pins, "left", "right", 0.0, 1.0, false);
        let clip = generate_keyframed_clip(
            &rig,
            &KeyframeClipSpec {
                name: "drop".into(),
                duration: 0.5,
                fps: 10.0,
                looped: false,
                in_place_speed_mps: None,
                keys,
                pins,
                couplings: Vec::new(),
                aims: Vec::new(),
                morph_keys: Vec::new(),
            },
        );
        let l_rot = clip.link_tracks[l_ua.0].rotations[0];
        let r_rot = clip.link_tracks[r_ua.0].rotations[0];
        // Rest bone points +Z locally; verify world tail drops symmetrically in Z!
        let l_dir = l_rot.rotate_vec3(Vec3::Z);
        let r_dir = r_rot.rotate_vec3(Vec3::Z);
        assert!((l_dir.z + std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-4, "l_dir={l_dir:?}");
        assert!((r_dir.z + std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-4, "r_dir={r_dir:?}");
    }

    #[test]
    fn spread_distributes_spine_yaw_and_pin_keeps_ball_grounded() {
        let rig = make_test_humanoid();
        let spine = rig.link_id("spine").unwrap();
        let chest = rig.link_id("chest").unwrap();
        let uchest = rig.link_id("upperChest").unwrap();
        let l_foot = rig.link_id("leftFoot").unwrap();
        let l_thigh = rig.link_id("leftUpperLeg").unwrap();
        let l_shin = rig.link_id("leftLowerLeg").unwrap();
        let l_toes = rig.link_id("leftToes").unwrap();

        let clip = generate_keyframed_clip(
            &rig,
            &KeyframeClipSpec {
                name: "pin_test".into(),
                duration: 1.0,
                fps: 20.0,
                looped: false,
                in_place_speed_mps: Some(0.6),
                keys: vec![
                    KeyframeSpec {
                        time_s: 0.0,
                        link: spine,
                        rot_deg: Some(Vec3::new(0.0, 0.0, 12.0)),
                        twist_deg: None,
                        move_m: None,
                        ease: EaseMode::Linear,
                    },
                    KeyframeSpec {
                        time_s: 0.0,
                        link: l_thigh,
                        rot_deg: Some(Vec3::new(0.0, -20.0, 0.0)),
                        twist_deg: None,
                        move_m: None,
                        ease: EaseMode::Linear,
                    },
                    KeyframeSpec {
                        time_s: 0.0,
                        link: l_foot,
                        rot_deg: Some(Vec3::new(0.0, -15.0, 0.0)),
                        twist_deg: None,
                        move_m: None,
                        ease: EaseMode::Linear,
                    },
                    KeyframeSpec {
                        time_s: 0.5,
                        link: l_thigh,
                        rot_deg: Some(Vec3::new(0.0, 12.0, 0.0)),
                        twist_deg: None,
                        move_m: None,
                        ease: EaseMode::Smoothstep,
                    },
                    KeyframeSpec {
                        time_s: 0.5,
                        link: l_foot,
                        rot_deg: Some(Vec3::new(0.0, 20.0, 0.0)),
                        twist_deg: None,
                        move_m: None,
                        ease: EaseMode::Smoothstep,
                    },
                ],
                pins: vec![FootPinSpec {
                    foot_link: l_foot,
                    toes_link: Some(l_toes),
                    t0: 0.0,
                    t1: 0.5,
                    fade: 0.05,
                }],
                couplings: vec![CouplingRule::Spread {
                    links: vec![spine, chest, uchest],
                }],
                aims: Vec::new(),
                morph_keys: Vec::new(),
            },
        );
        // Verify spread gave spine 4 deg, chest 8 deg, upperChest 12 deg in world space
        let ang_s = clip.link_tracks[spine.0].rotations[0].angle_between(rig.links[spine.0].rest_world.rot).to_degrees();
        let ang_c = clip.link_tracks[chest.0].rotations[0].angle_between(rig.links[chest.0].rest_world.rot).to_degrees();
        let ang_u = clip.link_tracks[uchest.0].rotations[0].angle_between(rig.links[uchest.0].rest_world.rot).to_degrees();
        assert!((ang_s - 4.0).abs() < 0.2, "expected spine 4 deg, got {ang_s}");
        assert!((ang_c - 8.0).abs() < 0.2, "expected chest 8 deg, got {ang_c}");
        assert!((ang_u - 12.0).abs() < 0.2, "expected upperChest 12 deg, got {ang_u}");

        // Verify pinned foot ball travels backward smoothly at ~-0.6 m/s with constant ground height
        let foot_seg_loc = rig.links[l_foot.0]
            .rest_world
            .inverse_rigid()
            .transform_point(rig.bone_segment_world(l_foot).1);
        let f_mid = 5usize; // t = 0.25s (flat/push-off)
        let f_next = 6usize; // t = 0.30s
        let ball_a = Transform::from_pos_rot(
            clip.link_tracks[l_foot.0].positions[f_mid],
            clip.link_tracks[l_foot.0].rotations[f_mid],
        )
        .transform_point(foot_seg_loc);
        let ball_b = Transform::from_pos_rot(
            clip.link_tracks[l_foot.0].positions[f_next],
            clip.link_tracks[l_foot.0].rotations[f_next],
        )
        .transform_point(foot_seg_loc);
        let vx = (ball_b.x - ball_a.x) / 0.05;
        assert!((vx + 0.6).abs() < 0.08, "expected ball vx ~ -0.6, got {vx}");
        assert!((ball_a.z - 0.025).abs() < 0.015, "ball_a.z={}", ball_a.z);
        let _ = l_shin;
    }

    #[test]
    fn axial_twist_mirrors_cleanly_and_limits_clamp_with_exceedance() {
        let mut rig = make_test_humanoid();
        let l_ua = rig.link_id("leftUpperArm").unwrap();
        let r_ua = rig.link_id("rightUpperArm").unwrap();
        // Set twist limit [-30, 30] deg on both arms (mirrored)
        rig.set_bone_limits(l_ua, None, Some(100.0), Some((-30.0, 30.0))).unwrap();
        rig.set_bone_limits(r_ua, None, Some(100.0), Some((-30.0, 30.0))).unwrap();

        let mut keys = vec![KeyframeSpec {
            time_s: 0.0,
            link: l_ua,
            rot_deg: Some(Vec3::new(-30.0, 0.0, 0.0)),
            twist_deg: Some(50.0), // exceeds +30 deg limit by 20 deg
            move_m: None,
            ease: EaseMode::Linear,
        }];
        let mut pins = Vec::new();
        mirror_side_keys(&rig, &mut keys, &mut pins, "left", "right", 0.0, 1.0, false);
        assert_eq!(keys.len(), 2);
        assert_eq!(keys[1].twist_deg, Some(-50.0));

        let clip = generate_keyframed_clip(
            &rig,
            &KeyframeClipSpec {
                name: "twist_clamp".into(),
                duration: 0.5,
                fps: 10.0,
                looped: false,
                in_place_speed_mps: None,
                keys,
                pins,
                couplings: Vec::new(),
                aims: Vec::new(),
                morph_keys: Vec::new(),
            },
        );
        assert_eq!(clip.joint_limit_exceedances.len(), 2);
        for (_, ov) in &clip.joint_limit_exceedances {
            assert!((ov.to_degrees() - 20.0).abs() < 1.0, "ov_deg={}", ov.to_degrees());
        }
    }
}
