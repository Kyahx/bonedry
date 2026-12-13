use crate::coords::{z_up_to_gltf_quat, z_up_to_gltf_vec3};
use bonedry_core::{
    Clip, ExportArtifact, ExportContext, ExporterAddon, Quat, RigGraph, Vec3,
};
use serde_json::{json, Value};

struct BinBuilder {
    data: Vec<u8>,
    buffer_views: Vec<Value>,
    accessors: Vec<Value>,
}

impl BinBuilder {
    fn new() -> Self {
        Self { data: Vec::new(), buffer_views: Vec::new(), accessors: Vec::new() }
    }

    fn align4(&mut self) {
        while self.data.len() % 4 != 0 {
            self.data.push(0);
        }
    }

    fn push_f32_scalars(&mut self, vals: &[f32], include_minmax: bool) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        let mut min_v = f32::INFINITY;
        let mut max_v = f32::NEG_INFINITY;
        for &v in vals {
            min_v = min_v.min(v);
            max_v = max_v.max(v);
            self.data.extend_from_slice(&v.to_le_bytes());
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        }));
        let acc_idx = self.accessors.len();
        let mut acc = json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": vals.len(),
            "type": "SCALAR"
        });
        if include_minmax && !vals.is_empty() {
            acc["min"] = json!([min_v]);
            acc["max"] = json!([max_v]);
        }
        self.accessors.push(acc);
        acc_idx
    }

    fn push_vec3_f32(&mut self, vals: &[[f32; 3]], target: Option<u32>, include_minmax: bool) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        let mut min_v = [f32::INFINITY; 3];
        let mut max_v = [f32::NEG_INFINITY; 3];
        for v in vals {
            for k in 0..3 {
                min_v[k] = min_v[k].min(v[k]);
                max_v[k] = max_v[k].max(v[k]);
                self.data.extend_from_slice(&v[k].to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        let mut bv = json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        });
        if let Some(t) = target {
            bv["target"] = json!(t);
        }
        self.buffer_views.push(bv);
        let acc_idx = self.accessors.len();
        let mut acc = json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": vals.len(),
            "type": "VEC3"
        });
        if include_minmax && !vals.is_empty() {
            acc["min"] = json!(min_v);
            acc["max"] = json!(max_v);
        }
        self.accessors.push(acc);
        acc_idx
    }

    fn push_vec4_f32(&mut self, vals: &[[f32; 4]], target: Option<u32>) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for v in vals {
            for &c in v {
                self.data.extend_from_slice(&c.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        let mut bv = json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        });
        if let Some(t) = target {
            bv["target"] = json!(t);
        }
        self.buffer_views.push(bv);
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": vals.len(),
            "type": "VEC4"
        }));
        acc_idx
    }

    fn push_vec4_u16(&mut self, vals: &[[u16; 4]], target: Option<u32>) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for v in vals {
            for &c in v {
                self.data.extend_from_slice(&c.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        let mut bv = json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        });
        if let Some(t) = target {
            bv["target"] = json!(t);
        }
        self.buffer_views.push(bv);
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5123,
            "count": vals.len(),
            "type": "VEC4"
        }));
        acc_idx
    }

    fn push_mat4_f32(&mut self, mats: &[[f32; 16]]) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for m in mats {
            for &c in m {
                self.data.extend_from_slice(&c.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        }));
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": mats.len(),
            "type": "MAT4"
        }));
        acc_idx
    }

    fn push_indices_u32(&mut self, tris: &[[u32; 3]]) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for tri in tris {
            for &idx in tri {
                self.data.extend_from_slice(&idx.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length,
            "target": 34963
        }));
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5125,
            "count": tris.len() * 3,
            "type": "SCALAR"
        }));
        acc_idx
    }
}

/// Export `rig` + optional baked `clip` to a self-contained glTF 2.0 `.glb` binary.
/// Automatically converts Z-up -> glTF RH Y-up and enforces quaternion hemisphere continuity.
/// One morph target slot of an exported mesh, in `primitive.targets` order.
enum MorphSlot {
    /// A sculpted `morph_target()`.
    Sculpted(String),
    /// Upstream's stand-in facial target for a `blink_cycle`/`lip_sync` channel no sculpted target takes.
    StandIn(&'static str),
}

/// Stand-in facial target offset (glTF Y-up meters, every vertex), as upstream writes it.
fn stand_in_delta(channel: &str) -> [f32; 3] {
    match channel {
        "blink" => [0.0, -0.004, 0.0],
        "jaw_open" => [0.0, -0.012, 0.004],
        _ => [0.006, 0.004, 0.002],
    }
}

/// Write the morph targets `slots` of `mesh` (`vcount` vertices) onto every primitive of `mesh_json`,
/// with `weights` (all 0) and `extras.targetNames`. glTF 2.0 3.7.2.2: all primitives of a mesh MUST
/// have the same number of targets in the same order. Each primitive here uses all mesh vertices.
fn attach_morph_targets(
    bin: &mut BinBuilder,
    mesh_json: &mut Value,
    mesh: &bonedry_core::TriMesh,
    vcount: usize,
    slots: &[MorphSlot],
) {
    let mut targets_json: Vec<Value> = Vec::with_capacity(slots.len());
    let mut names: Vec<&str> = Vec::with_capacity(slots.len());
    for slot in slots {
        let data: Vec<[f32; 3]> = match slot {
            MorphSlot::Sculpted(name) => {
                let mt = mesh.morph_targets.iter().find(|m| &m.name == name);
                (0..vcount)
                    .map(|vi| {
                        let d = mt.and_then(|m| m.position_deltas.get(vi).copied()).unwrap_or(Vec3::ZERO);
                        z_up_to_gltf_vec3(d).to_f32_array()
                    })
                    .collect()
            }
            MorphSlot::StandIn(ch) => vec![stand_in_delta(ch); vcount],
        };
        // POSITION accessors of morph targets MUST have min/max (glTF 2.0 3.7.2.2)
        let acc = bin.push_vec3_f32(&data, Some(34962), true);
        targets_json.push(json!({ "POSITION": acc }));
        names.push(match slot {
            MorphSlot::Sculpted(n) => n.as_str(),
            MorphSlot::StandIn(ch) => ch,
        });
    }
    if let Some(prims) = mesh_json["primitives"].as_array_mut() {
        for prim in prims {
            prim["targets"] = json!(targets_json);
        }
    }
    mesh_json["weights"] = json!(vec![0.0f32; slots.len()]);
    mesh_json["extras"] = json!({ "targetNames": names });
}

pub fn export_glb_bytes(rig: &RigGraph, clip: Option<&Clip>) -> Result<Vec<u8>, String> {
    let mut bin = BinBuilder::new();
    let mut nodes: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut materials: Vec<Value> = Vec::new();
    let mut root_children: Vec<usize> = Vec::new();

    // Node 0: assembly root
    nodes.push(json!({
        "name": rig.name,
        "children": []
    }));

    let mut link_node_idx: Vec<usize> = Vec::with_capacity(rig.links.len());

    // Sculpted morph targets (`morph_target()`). With none, facial channels export exactly as upstream.
    let has_target = |n: &str| {
        rig.skinned_meshes
            .iter()
            .any(|sm| sm.mesh.morph_targets.iter().any(|m| m.name == n))
    };
    let any_sculpted = rig.skinned_meshes.iter().any(|sm| !sm.mesh.morph_targets.is_empty());
    // Facial channels no sculpted target takes keep upstream's stand-in targets, decided for all clips
    // up front so every clip's weights match the target count.
    let stand_in: Vec<&'static str> = if any_sculpted {
        let unrouted: Vec<&'static str> = clip
            .map(|c| c.all_clips().into_iter().flat_map(|cc| cc.unrouted_facial_channels(has_target)).collect())
            .unwrap_or_default();
        bonedry_core::FACIAL_CHANNELS.into_iter().filter(|ch| unrouted.contains(ch)).collect()
    } else {
        Vec::new()
    };
    // Stand-in host as upstream: the head link's mesh, else the first skinned mesh
    let stand_in_head = rig.link_id("head").filter(|h| rig.links[h.0].mesh.is_some());
    // (node index, target slots) of every mesh node that carries morph targets in the sculpted path
    let mut morph_nodes: Vec<(usize, Vec<MorphSlot>)> = Vec::new();

    // Link nodes are exported flat (world rest TRS under the root), so record each link's
    // kinematic-tree parent as metadata for external graders that need to pose the skeleton.
    let mut tree_parent: Vec<Option<usize>> = vec![None; rig.links.len()];
    for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
        if let Some(slot) = tree_parent.get_mut(j.child.0) {
            *slot = Some(j.parent.0);
        }
    }

    for (li, link) in rig.links.iter().enumerate() {
        let pos_y = z_up_to_gltf_vec3(link.rest_world.pos).to_f32_array();
        let rot_y = z_up_to_gltf_quat(link.rest_world.rot).to_xyzw_f32();
        let scl_y = [
            link.rest_world.scale.x as f32,
            link.rest_world.scale.z as f32,
            link.rest_world.scale.y as f32,
        ];

        let mut node = json!({
            "name": link.name,
            "translation": pos_y,
            "rotation": rot_y,
            "scale": scl_y
        });
        if let Some(p) = tree_parent[li].and_then(|p| rig.links.get(p)) {
            node["extras"] = json!({ "bonedry_parent": p.name });
        }

        if let Some(ref mesh) = link.mesh {
            let pos_data: Vec<[f32; 3]> = mesh
                .positions
                .iter()
                .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
                .collect();
            let nrm_data: Vec<[f32; 3]> = mesh
                .normals
                .iter()
                .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
                .collect();
            let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
            let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
            let idx_acc = bin.push_indices_u32(&mesh.indices);

            let mat_idx = materials.len();
            materials.push(json!({
                "name": mesh.material.name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": mesh.material.base_color,
                    "metallicFactor": mesh.material.metallic,
                    "roughnessFactor": mesh.material.roughness
                }
            }));

            let mesh_idx = meshes.len();
            let mut mesh_json = json!({
                "name": mesh.name,
                "primitives": [{
                    "attributes": {
                        "POSITION": pos_acc,
                        "NORMAL": nrm_acc
                    },
                    "indices": idx_acc,
                    "material": mat_idx
                }]
            });
            if !stand_in.is_empty() && stand_in_head.is_some_and(|h| h.0 == li) && !mesh.positions.is_empty() {
                let slots: Vec<MorphSlot> = stand_in.iter().map(|ch| MorphSlot::StandIn(ch)).collect();
                attach_morph_targets(&mut bin, &mut mesh_json, mesh, mesh.positions.len(), &slots);
                morph_nodes.push((nodes.len(), slots));
            }
            meshes.push(mesh_json);
            node["mesh"] = json!(mesh_idx);
        }

        let ni = nodes.len();
        nodes.push(node);
        root_children.push(ni);
        link_node_idx.push(ni);

        // Preserve Hullyeah / UE `UCX_<link>_<idx>` convex collision hulls as rigid child nodes
        if !link.collision_hulls.is_empty() {
            let mut ucx_children: Vec<usize> = Vec::with_capacity(link.collision_hulls.len());
            for (hi, hull) in link.collision_hulls.iter().enumerate() {
                let h_name = format!("UCX_{}_{:02}", link.name, hi);
                let pos_data: Vec<[f32; 3]> = hull
                    .positions
                    .iter()
                    .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
                    .collect();
                let nrm_data: Vec<[f32; 3]> = hull
                    .normals
                    .iter()
                    .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
                    .collect();
                let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
                let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
                let idx_acc = bin.push_indices_u32(&hull.indices);

                let hull_mesh_idx = meshes.len();
                meshes.push(json!({
                    "name": h_name,
                    "primitives": [{
                        "attributes": {
                            "POSITION": pos_acc,
                            "NORMAL": nrm_acc
                        },
                        "indices": idx_acc
                    }]
                }));
                let h_node_idx = nodes.len();
                nodes.push(json!({
                    "name": h_name,
                    "mesh": hull_mesh_idx
                }));
                ucx_children.push(h_node_idx);
            }
            nodes[ni]["children"] = json!(ucx_children);
        }
    }

    // Milestone 2: Export glTF 2.0 `skins` (`JOINTS_0`, `WEIGHTS_0`, `inverseBindMatrices`)
    let mut skins: Vec<Value> = Vec::new();
    for (smi, sm) in rig.skinned_meshes.iter().enumerate() {
        let pos_data: Vec<[f32; 3]> = sm
            .mesh
            .positions
            .iter()
            .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
            .collect();
        let nrm_data: Vec<[f32; 3]> = sm
            .mesh
            .normals
            .iter()
            .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
            .collect();
        let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
        let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
        let jnt_acc = bin.push_vec4_u16(&sm.joints, Some(34962));
        let wgt_acc = bin.push_vec4_f32(&sm.weights, Some(34962));
        let idx_acc = bin.push_indices_u32(&sm.mesh.indices);

        let mat_idx = materials.len();
        materials.push(json!({
            "name": sm.mesh.material.name,
            "pbrMetallicRoughness": {
                "baseColorFactor": sm.mesh.material.base_color,
                "metallicFactor": sm.mesh.material.metallic,
                "roughnessFactor": sm.mesh.material.roughness
            }
        }));

        let mesh_idx = meshes.len();
        let mut mesh_json = json!({
            "name": sm.name,
            "primitives": [{
                "attributes": {
                    "POSITION": pos_acc,
                    "NORMAL": nrm_acc,
                    "JOINTS_0": jnt_acc,
                    "WEIGHTS_0": wgt_acc
                },
                "indices": idx_acc,
                "material": mat_idx
            }]
        });
        let mut slots: Vec<MorphSlot> = sm
            .mesh
            .morph_targets
            .iter()
            .map(|mt| MorphSlot::Sculpted(mt.name.clone()))
            .collect();
        if smi == 0 && stand_in_head.is_none() && !sm.mesh.positions.is_empty() {
            slots.extend(stand_in.iter().map(|ch| MorphSlot::StandIn(ch)));
        }
        let morph_slots = if slots.is_empty() {
            None
        } else {
            attach_morph_targets(&mut bin, &mut mesh_json, &sm.mesh, sm.mesh.positions.len(), &slots);
            Some(slots)
        };
        meshes.push(mesh_json);

        // Build column-major glTF Y-up inverseBindMatrices (MAT4)
        let mut ibms: Vec<[f32; 16]> = Vec::with_capacity(sm.inverse_bind_transforms.len());
        let mut joint_node_ids: Vec<usize> = Vec::with_capacity(sm.joint_links.len());
        for (ji, &lid) in sm.joint_links.iter().enumerate() {
            joint_node_ids.push(link_node_idx[lid.0]);
            let ibm_z = sm.inverse_bind_transforms[ji];
            let ibm_y = crate::coords::z_up_to_gltf_transform(&ibm_z);
            let r = ibm_y.rot.to_mat3();
            let c0 = r.cols[0] * ibm_y.scale.x;
            let c1 = r.cols[1] * ibm_y.scale.y;
            let c2 = r.cols[2] * ibm_y.scale.z;
            let t = ibm_y.pos;
            ibms.push([
                c0.x as f32, c0.y as f32, c0.z as f32, 0.0,
                c1.x as f32, c1.y as f32, c1.z as f32, 0.0,
                c2.x as f32, c2.y as f32, c2.z as f32, 0.0,
                t.x as f32,  t.y as f32,  t.z as f32,  1.0,
            ]);
        }
        let ibm_acc = bin.push_mat4_f32(&ibms);
        let skin_idx = skins.len();
        skins.push(json!({
            "name": format!("{}_skin", sm.name),
            "inverseBindMatrices": ibm_acc,
            "joints": joint_node_ids
        }));

        let sm_node_idx = nodes.len();
        nodes.push(json!({
            "name": sm.name,
            "mesh": mesh_idx,
            "skin": skin_idx
        }));
        if let Some(slots) = morph_slots {
            morph_nodes.push((sm_node_idx, slots));
        }
        root_children.push(sm_node_idx);
    }

    // Export 3D XPBD cloth garments as double-sided glTF meshes with morph-target vertex animation
    let mut cloth_morph_tracks: Vec<(usize, usize, Vec<f32>)> = Vec::new(); // (node_idx, n_targets, weights_flat)
    for cloth in &rig.cloths {
        let rest_mesh = bonedry_core::TriMesh::new(
            cloth.name.clone(),
            cloth.rest_positions.clone(),
            cloth.triangles.clone(),
        );
        let pos_data: Vec<[f32; 3]> = rest_mesh
            .positions
            .iter()
            .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
            .collect();
        let nrm_data: Vec<[f32; 3]> = rest_mesh
            .normals
            .iter()
            .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
            .collect();
        let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
        let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
        let idx_acc = bin.push_indices_u32(&cloth.triangles);

        let mat_idx = materials.len();
        materials.push(json!({
            "name": format!("{}_mat", cloth.name),
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": cloth.color,
                "metallicFactor": 0.02,
                "roughnessFactor": 0.82
            }
        }));

        let mut prim = json!({
            "attributes": {
                "POSITION": pos_acc,
                "NORMAL": nrm_acc
            },
            "indices": idx_acc,
            "material": mat_idx
        });

        let mut default_weights: Vec<f32> = Vec::new();
        let mut morph_weights_anim: Option<(usize, Vec<f32>)> = None;
        if let Some(c) = clip {
            if let Some(ct) = c.cloth_tracks.iter().find(|t| t.garment_name == cloth.name) {
                let nf = ct.frames.len();
                if nf >= 2 {
                    let k_targets = nf.min(8);
                    let mut target_frame_idx = Vec::with_capacity(k_targets);
                    for k in 0..k_targets {
                        target_frame_idx.push((k * (nf - 1)) / (k_targets - 1));
                    }
                    let mut targets_json = Vec::with_capacity(k_targets);
                    for &tfi in &target_frame_idx {
                        let deltas: Vec<[f32; 3]> = ct.frames[tfi]
                            .iter()
                            .zip(cloth.rest_positions.iter())
                            .map(|(&p, &p0)| z_up_to_gltf_vec3(p - p0).to_f32_array())
                            .collect();
                        let d_acc = bin.push_vec3_f32(&deltas, Some(34962), true);
                        targets_json.push(json!({ "POSITION": d_acc }));
                    }
                    prim["targets"] = Value::Array(targets_json);
                    default_weights = vec![0.0f32; k_targets];
                    default_weights[0] = 1.0;

                    // Piecewise-linear morph weights per clip frame
                    let mut w_flat = Vec::with_capacity(nf * k_targets);
                    for fi in 0..nf {
                        let mut row = vec![0.0f32; k_targets];
                        let s = (fi as f64) * ((k_targets - 1) as f64) / ((nf - 1) as f64);
                        let i0 = (s.floor() as usize).min(k_targets - 2);
                        let frac = (s - (i0 as f64)).clamp(0.0, 1.0) as f32;
                        row[i0] = 1.0 - frac;
                        row[i0 + 1] = frac;
                        w_flat.extend_from_slice(&row);
                    }
                    morph_weights_anim = Some((k_targets, w_flat));
                }
            }
        }

        let mesh_idx = meshes.len();
        let mut mesh_obj = json!({
            "name": format!("cloth_{}", cloth.name),
            "primitives": [prim]
        });
        if !default_weights.is_empty() {
            mesh_obj["weights"] = json!(default_weights);
        }
        meshes.push(mesh_obj);

        let c_node_idx = nodes.len();
        nodes.push(json!({
            "name": format!("cloth_{}", cloth.name),
            "mesh": mesh_idx
        }));
        root_children.push(c_node_idx);
        if let Some((k_targets, w_flat)) = morph_weights_anim {
            cloth_morph_tracks.push((c_node_idx, k_targets, w_flat));
        }
    }

    // Export named attachment sockets (`SOCKET_<name>`) parented to their owning link node
    for sock in &rig.sockets {
        let Some(&p_node) = link_node_idx.get(sock.parent.0) else {
            continue;
        };
        let t_y = z_up_to_gltf_vec3(sock.local_offset).to_f32_array();
        let r_y = z_up_to_gltf_quat(sock.local_rot).normalize().to_xyzw_f32();
        let s_y = [sock.scale.x as f32, sock.scale.z as f32, sock.scale.y as f32];
        let s_node = nodes.len();
        nodes.push(json!({
            "name": format!("SOCKET_{}", sock.name),
            "translation": t_y,
            "rotation": r_y,
            "scale": s_y,
            "extras": { "bonedry_socket": true }
        }));
        if let Some(arr) = nodes[p_node].get_mut("children").and_then(|v| v.as_array_mut()) {
            arr.push(json!(s_node));
        } else {
            nodes[p_node]["children"] = json!([s_node]);
        }
    }

    // Export equipped weapon/prop meshes parented directly to their owning link node
    for prop in &rig.equipped_props {
        let Some(&p_node) = link_node_idx.get(prop.parent.0) else {
            continue;
        };
        let pos_data: Vec<[f32; 3]> = prop
            .mesh
            .positions
            .iter()
            .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
            .collect();
        let nrm_data: Vec<[f32; 3]> = prop
            .mesh
            .normals
            .iter()
            .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
            .collect();
        let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
        let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
        let idx_acc = bin.push_indices_u32(&prop.mesh.indices);
        let mat_idx = materials.len();
        materials.push(json!({
            "name": prop.mesh.material.name,
            "pbrMetallicRoughness": {
                "baseColorFactor": prop.mesh.material.base_color,
                "metallicFactor": prop.mesh.material.metallic,
                "roughnessFactor": prop.mesh.material.roughness
            }
        }));
        let mesh_idx = meshes.len();
        meshes.push(json!({
            "name": prop.name,
            "primitives": [{
                "attributes": { "POSITION": pos_acc, "NORMAL": nrm_acc },
                "indices": idx_acc,
                "material": mat_idx
            }]
        }));
        let t_y = z_up_to_gltf_vec3(prop.local_offset).to_f32_array();
        let r_y = z_up_to_gltf_quat(prop.local_rot).normalize().to_xyzw_f32();
        let ep_node = nodes.len();
        nodes.push(json!({
            "name": format!("PROP_{}", prop.name),
            "mesh": mesh_idx,
            "translation": t_y,
            "rotation": r_y,
            "extras": { "bonedry_equipped_prop": true, "socket": prop.socket_name }
        }));
        if let Some(arr) = nodes[p_node].get_mut("children").and_then(|v| v.as_array_mut()) {
            arr.push(json!(ep_node));
        } else {
            nodes[p_node]["children"] = json!([ep_node]);
        }
    }

    nodes[0]["children"] = json!(root_children);

    // Optional baked animation clip(s) — exports ALL clips in `pack_clips([...])` + gameplay events/hitboxes!
    let mut animations: Vec<Value> = Vec::new();
    if let Some(primary_clip) = clip {
        for (clip_idx, c) in primary_clip.all_clips().into_iter().enumerate() {
            if c.times.is_empty() || c.link_tracks.is_empty() {
                continue;
            }
            let times_f32: Vec<f32> = c.times.iter().map(|&t| t as f32).collect();
            let time_acc = bin.push_f32_scalars(&times_f32, true);
            let mut samplers: Vec<Value> = Vec::new();
            let mut channels: Vec<Value> = Vec::new();

            for tr in &c.link_tracks {
                let Some(&node_i) = link_node_idx.get(tr.link_id.0) else {
                    continue;
                };
                let t_vals: Vec<[f32; 3]> = tr
                    .positions
                    .iter()
                    .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
                    .collect();
                let mut prev_q: Option<Quat> = None;
                let r_vals: Vec<[f32; 4]> = tr
                    .rotations
                    .iter()
                    .map(|&q| {
                        let mut qy = z_up_to_gltf_quat(q).normalize();
                        if let Some(pq) = prev_q {
                            qy = qy.align_hemisphere(pq);
                        }
                        prev_q = Some(qy);
                        qy.to_xyzw_f32()
                    })
                    .collect();

                let t_acc = bin.push_vec3_f32(&t_vals, None, false);
                let r_acc = bin.push_vec4_f32(&r_vals, None);

                let s_t = samplers.len();
                samplers.push(json!({
                    "input": time_acc,
                    "interpolation": "LINEAR",
                    "output": t_acc
                }));
                channels.push(json!({
                    "sampler": s_t,
                    "target": { "node": node_i, "path": "translation" }
                }));

                let s_r = samplers.len();
                samplers.push(json!({
                    "input": time_acc,
                    "interpolation": "LINEAR",
                    "output": r_acc
                }));
                channels.push(json!({
                    "sampler": s_r,
                    "target": { "node": node_i, "path": "rotation" }
                }));
            }

            if clip_idx == 0 {
                for (c_node_idx, _k_targets, w_flat) in &cloth_morph_tracks {
                    let w_acc = bin.push_f32_scalars(w_flat, false);
                    let s_w = samplers.len();
                    samplers.push(json!({
                        "input": time_acc,
                        "interpolation": "LINEAR",
                        "output": w_acc
                    }));
                    channels.push(json!({
                        "sampler": s_w,
                        "target": { "node": *c_node_idx, "path": "weights" }
                    }));
                }
            }

            // Sculpted morph targets: one weights channel per mesh node, from keyed tracks, facial
            // channels routed by name, and stand-ins for the facial channels nothing else takes
            if any_sculpted {
                let wmap = c.morph_weights_by_target(has_target);
                let fac_live = c.facial.as_ref().filter(|f| !f.blink_weights.is_empty());
                // A stand-in moves only in clips where no sculpted target takes its channel
                let unrouted = c.unrouted_facial_channels(has_target);
                let nf = c.times.len();
                for (node_i, slots) in &morph_nodes {
                    let drives = slots.iter().any(|sl| match sl {
                        MorphSlot::Sculpted(n) => wmap.contains_key(n),
                        MorphSlot::StandIn(_) => fac_live.is_some(),
                    });
                    if !drives {
                        continue;
                    }
                    let mut w_flat: Vec<f32> = Vec::with_capacity(nf * slots.len());
                    for fi in 0..nf {
                        for sl in slots {
                            w_flat.push(match sl {
                                MorphSlot::Sculpted(n) => wmap.get(n).and_then(|w| w.get(fi).copied()).unwrap_or(0.0),
                                MorphSlot::StandIn(ch) if unrouted.contains(ch) => {
                                    fac_live.and_then(|f| f.channel(ch).get(fi).copied()).unwrap_or(0.0)
                                }
                                MorphSlot::StandIn(_) => 0.0,
                            });
                        }
                    }
                    let w_acc = bin.push_f32_scalars(&w_flat, false);
                    let s_w = samplers.len();
                    samplers.push(json!({
                        "input": time_acc,
                        "interpolation": "LINEAR",
                        "output": w_acc
                    }));
                    channels.push(json!({
                        "sampler": s_w,
                        "target": { "node": *node_i, "path": "weights" }
                    }));
                }
            }

            // Emit glTF 2.0 facial morph targets (`blink`, `jaw_open`, `smile`) if `c.facial` is present
            if let Some(ref fac) = c.facial.as_ref().filter(|_| !any_sculpted) {
                if !fac.blink_weights.is_empty() && !meshes.is_empty() {
                    // Attach 3 facial morph targets to the first skinned mesh (or head link mesh) once
                    let target_mesh_and_node = rig
                        .link_id("head")
                        .and_then(|hid| {
                            let ni = *link_node_idx.get(hid.0)?;
                            let mi = nodes[ni].get("mesh").and_then(|v| v.as_u64())? as usize;
                            Some((mi, ni))
                        })
                        .or_else(|| {
                            nodes.iter().enumerate().find_map(|(ni, n)| {
                                n.get("skin")?;
                                let mi = n.get("mesh").and_then(|v| v.as_u64())? as usize;
                                Some((mi, ni))
                            })
                        });
                    if let Some((mi, ni)) = target_mesh_and_node {
                        if meshes[mi]["primitives"][0].get("targets").is_none() {
                            let pos_acc_i = meshes[mi]["primitives"][0]["attributes"]["POSITION"]
                                .as_u64()
                                .unwrap_or(0) as usize;
                            let vcount = bin.accessors[pos_acc_i]["count"].as_u64().unwrap_or(0) as usize;
                            if vcount > 0 {
                                let d_blink = vec![[0.0_f32, -0.004, 0.0]; vcount];
                                let d_jaw = vec![[0.0_f32, -0.012, 0.004]; vcount];
                                let d_smile = vec![[0.006_f32, 0.004, 0.002]; vcount];
                                let a0 = bin.push_vec3_f32(&d_blink, Some(34962), true);
                                let a1 = bin.push_vec3_f32(&d_jaw, Some(34962), true);
                                let a2 = bin.push_vec3_f32(&d_smile, Some(34962), true);
                                meshes[mi]["primitives"][0]["targets"] = json!([
                                    { "POSITION": a0 },
                                    { "POSITION": a1 },
                                    { "POSITION": a2 }
                                ]);
                                meshes[mi]["weights"] = json!([0.0, 0.0, 0.0]);
                                meshes[mi]["extras"] = json!({ "targetNames": ["blink", "jaw_open", "smile"] });
                            }
                        }
                        if meshes[mi]["primitives"][0].get("targets").is_some() {
                            let nf = c.times.len();
                            let mut w_flat = Vec::with_capacity(nf * 3);
                            for fi in 0..nf {
                                w_flat.push(*fac.blink_weights.get(fi).unwrap_or(&0.0));
                                w_flat.push(*fac.jaw_open.get(fi).unwrap_or(&0.0));
                                w_flat.push(*fac.mouth_smile.get(fi).unwrap_or(&0.0));
                            }
                            let w_acc = bin.push_f32_scalars(&w_flat, false);
                            let s_w = samplers.len();
                            samplers.push(json!({
                                "input": time_acc,
                                "interpolation": "LINEAR",
                                "output": w_acc
                            }));
                            channels.push(json!({
                                "sampler": s_w,
                                "target": { "node": ni, "path": "weights" }
                            }));
                        }
                    }
                }
            }

            let mut anim_json = json!({
                "name": c.name,
                "samplers": samplers,
                "channels": channels
            });
            if !c.events.is_empty() || !c.hitboxes.is_empty() || c.facial.is_some() {
                anim_json["extras"] = json!({
                    "bonedry": {
                        "root_motion": c.root_motion_mode,
                        "events": c.events,
                        "hitboxes": c.hitboxes,
                        "facial": c.facial,
                    }
                });
            }
            animations.push(anim_json);
        }
    }

    bin.align4();

    let mut gltf = json!({
        "asset": {
            "version": "2.0",
            "generator": concat!("BoneDry ", env!("CARGO_PKG_VERSION"))
        },
        "scene": 0,
        "scenes": [{ "name": rig.name, "nodes": [0] }],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "buffers": [{ "byteLength": bin.data.len() }],
        "bufferViews": bin.buffer_views,
        "accessors": bin.accessors
    });
    if !skins.is_empty() {
        gltf["skins"] = json!(skins);
    }
    if !animations.is_empty() {
        gltf["animations"] = json!(animations);
    }

    let mut json_bytes = serde_json::to_vec(&gltf).map_err(|e| e.to_string())?;
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }

    let total_len = 12 + 8 + json_bytes.len() + 8 + bin.data.len();
    let mut glb = Vec::with_capacity(total_len);
    glb.extend_from_slice(b"glTF");
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());

    glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534Au32.to_le_bytes());
    glb.extend_from_slice(&json_bytes);

    glb.extend_from_slice(&(bin.data.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x004E_4942u32.to_le_bytes());
    glb.extend_from_slice(&bin.data);

    let _ = Vec3::ZERO; // keep import clean
    Ok(glb)
}

/// Core canonical glTF 2.0 `.glb` exporter registered by default in `AddonRegistry`.
pub struct GlbExporter;

impl ExporterAddon for GlbExporter {
    fn id(&self) -> &str {
        "core.glb"
    }

    fn extensions(&self) -> &[&str] {
        &[".glb"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes = export_glb_bytes(ctx.rig, ctx.clip)?;
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "model/gltf-binary".into(),
        }])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skinned_morph_targets_and_weight_animation_export() {
        let mut rig = RigGraph::new("morph_hero");
        let root = rig.add_bone_world("head", None, Vec3::ZERO, Vec3::new(0.0, 0.0, 0.4), None);
        let mut head_box = bonedry_core::TriMesh::make_box("body", 0.3, 0.3, 0.4);
        head_box.add_morph_stroke("blink", Vec3::new(0.1, 0.03, 0.1), 0.15, Vec3::new(0.0, 0.0, -0.02), true, None, None);
        head_box.add_morph_stroke("happy", Vec3::new(0.1, 0.04, 0.0), 0.15, Vec3::new(-0.01, 0.01, 0.02), true, None, None);
        let nv = head_box.positions.len();
        rig.skinned_meshes.push(bonedry_core::SkinnedMesh {
            name: "head_skin".into(),
            mesh: std::sync::Arc::new(head_box),
            rest_world: bonedry_core::Transform::IDENTITY,
            joint_links: vec![root],
            inverse_bind_transforms: vec![bonedry_core::Transform::IDENTITY],
            joints: vec![[0, 0, 0, 0]; nv],
            weights: vec![[1.0, 0.0, 0.0, 0.0]; nv],
            cor_centers: None,
            deform_mode: bonedry_core::DeformMode::Lbs,
        });

        let mut clip = Clip::new("emote", 0.5, 10.0, false);
        clip.link_tracks = rig
            .links
            .iter()
            .map(|l| bonedry_core::LinkTrack {
                link_id: l.id,
                link_name: l.name.clone(),
                positions: vec![l.rest_world.pos; clip.num_frames()],
                rotations: vec![l.rest_world.rot; clip.num_frames()],
                scales: vec![l.rest_world.scale; clip.num_frames()],
            })
            .collect();
        clip.morph_tracks.push(bonedry_core::MorphTrack {
            target_name: "blink".into(),
            weights: vec![0.0, 0.5, 1.0, 0.5, 0.0, 0.0],
        });

        let glb = export_glb_bytes(&rig, Some(&clip)).expect("export morph glb");
        let jlen = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        let j: Value = serde_json::from_slice(&glb[20..20 + jlen]).unwrap();
        let mesh = &j["meshes"][0];
        assert_eq!(mesh["weights"], json!([0.0, 0.0]));
        assert_eq!(mesh["extras"]["targetNames"], json!(["blink", "happy"]));
        assert_eq!(mesh["primitives"][0]["targets"].as_array().unwrap().len(), 2);
        let chs = j["animations"][0]["channels"].as_array().unwrap();
        let w: Vec<&Value> = chs.iter().filter(|c| c["target"]["path"] == "weights").collect();
        assert_eq!(w.len(), 1);
        let s = &j["animations"][0]["samplers"][w[0]["sampler"].as_u64().unwrap() as usize];
        assert_eq!(j["accessors"][s["output"].as_u64().unwrap() as usize]["count"], json!(12));
    }
}
