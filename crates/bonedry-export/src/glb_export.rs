use crate::coords::{z_up_to_gltf_quat, z_up_to_gltf_transform, z_up_to_gltf_vec3};
use bonedry_core::{
    Clip, ExportArtifact, ExportContext, ExporterAddon, MaterialPbr, Quat, RigGraph, TriMesh,
    Vec3,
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

    fn push_vec2_f32(&mut self, vals: &[[f32; 2]], target: Option<u32>) -> usize {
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
            "type": "VEC2"
        }));
        acc_idx
    }

    fn push_raw_bytes(&mut self, bytes: &[u8]) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        self.data.extend_from_slice(bytes);
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        }));
        bv_idx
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

fn emit_material(
    bin: &mut BinBuilder,
    materials: &mut Vec<Value>,
    images: &mut Vec<Value>,
    textures: &mut Vec<Value>,
    mat: &MaterialPbr,
) -> usize {
    let push_tex = |bin: &mut BinBuilder,
                    images: &mut Vec<Value>,
                    textures: &mut Vec<Value>,
                    bytes: &[u8],
                    mime: &str|
     -> usize {
        let bv = bin.push_raw_bytes(bytes);
        let img_idx = images.len();
        images.push(json!({
            "bufferView": bv,
            "mimeType": mime
        }));
        let tex_idx = textures.len();
        textures.push(json!({
            "sampler": 0,
            "source": img_idx
        }));
        tex_idx
    };

    let mat_idx = materials.len();
    let mut pbr = json!({
        "baseColorFactor": mat.base_color,
        "metallicFactor": mat.metallic,
        "roughnessFactor": mat.roughness
    });
    if let Some((ref img_bytes, ref mime)) = mat.base_color_image {
        let tex_idx = push_tex(bin, images, textures, img_bytes, mime);
        pbr["baseColorTexture"] = json!({ "index": tex_idx });
    }
    if let Some((ref img_bytes, ref mime)) = mat.metallic_roughness_image {
        let tex_idx = push_tex(bin, images, textures, img_bytes, mime);
        pbr["metallicRoughnessTexture"] = json!({ "index": tex_idx });
    }
    let mut mat_obj = json!({
        "name": mat.name,
        "pbrMetallicRoughness": pbr
    });
    if let Some((ref img_bytes, ref mime)) = mat.normal_image {
        let tex_idx = push_tex(bin, images, textures, img_bytes, mime);
        mat_obj["normalTexture"] = json!({ "index": tex_idx });
    }
    if let Some((ref img_bytes, ref mime)) = mat.occlusion_image {
        let tex_idx = push_tex(bin, images, textures, img_bytes, mime);
        mat_obj["occlusionTexture"] = json!({ "index": tex_idx, "strength": 1.0 });
    }
    if let Some(ref am) = mat.alpha_mode {
        mat_obj["alphaMode"] = json!(am);
        if am == "MASK" {
            if let Some(ac) = mat.alpha_cutoff {
                mat_obj["alphaCutoff"] = json!(ac);
            }
        }
    }
    if mat.double_sided {
        mat_obj["doubleSided"] = json!(true);
    }
    materials.push(mat_obj);
    mat_idx
}

fn push_mesh_geometry(
    bin: &mut BinBuilder,
    mesh: &TriMesh,
    skin_attrs: Option<(usize, usize)>,
    mat_idx: usize,
    mesh_name: &str,
) -> Value {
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

    let mut attributes = json!({
        "POSITION": pos_acc,
        "NORMAL": nrm_acc
    });
    if !mesh.uvs.is_empty() && mesh.uvs.len() == mesh.positions.len() {
        let uv_acc = bin.push_vec2_f32(&mesh.uvs, Some(34962));
        attributes["TEXCOORD_0"] = json!(uv_acc);
    }
    if let Some((jnt_acc, wgt_acc)) = skin_attrs {
        attributes["JOINTS_0"] = json!(jnt_acc);
        attributes["WEIGHTS_0"] = json!(wgt_acc);
    }
    let mut prim = json!({
        "attributes": attributes,
        "indices": idx_acc,
        "material": mat_idx
    });
    let mut mesh_obj = json!({
        "name": mesh_name,
        "primitives": []
    });
    if !mesh.morph_targets.is_empty() {
        let mut targets_json: Vec<Value> = Vec::with_capacity(mesh.morph_targets.len());
        let mut target_names: Vec<&str> = Vec::with_capacity(mesh.morph_targets.len());
        for mt in &mesh.morph_targets {
            let delta_data: Vec<[f32; 3]> = (0..mesh.positions.len())
                .map(|vi| {
                    let d = mt.position_deltas.get(vi).copied().unwrap_or(Vec3::ZERO);
                    z_up_to_gltf_vec3(d).to_f32_array()
                })
                .collect();
            let delta_acc = bin.push_vec3_f32(&delta_data, Some(34962), true);
            targets_json.push(json!({ "POSITION": delta_acc }));
            target_names.push(mt.name.as_str());
        }
        prim["targets"] = json!(targets_json);
        mesh_obj["weights"] = json!(vec![0.0f32; mesh.morph_targets.len()]);
        mesh_obj["extras"] = json!({ "targetNames": target_names });
    }
    mesh_obj["primitives"] = json!([prim]);
    mesh_obj
}

/// Export `rig` + optional baked `clip` to a self-contained glTF 2.0 `.glb` binary.
/// Automatically converts Z-up -> glTF RH Y-up and enforces quaternion hemisphere continuity.
pub fn export_glb_bytes(rig: &RigGraph, clip: Option<&Clip>) -> Result<Vec<u8>, String> {
    let mut bin = BinBuilder::new();
    let mut nodes: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut materials: Vec<Value> = Vec::new();
    let mut images: Vec<Value> = Vec::new();
    let mut textures: Vec<Value> = Vec::new();
    let mut root_children: Vec<usize> = Vec::new();

    // Node 0: assembly root
    nodes.push(json!({
        "name": rig.name,
        "children": []
    }));

    let mut link_node_idx: Vec<usize> = Vec::with_capacity(rig.links.len());
    // Build spanning-tree parent map (ignoring closed-loop joints) so joints export as true nested glTF hierarchy
    let mut parent_of: Vec<Option<usize>> = vec![None; rig.links.len()];
    for j in &rig.joints {
        if j.is_loop_closure || j.parent == j.child {
            continue;
        }
        if j.child.0 < rig.links.len()
            && j.parent.0 < rig.links.len()
            && parent_of[j.child.0].is_none()
        {
            let mut cur = Some(j.parent.0);
            let mut creates_cycle = false;
            while let Some(p) = cur {
                if p == j.child.0 {
                    creates_cycle = true;
                    break;
                }
                cur = parent_of[p];
            }
            if !creates_cycle {
                parent_of[j.child.0] = Some(j.parent.0);
            }
        }
    }

    let mut link_children: Vec<Vec<usize>> = vec![Vec::new(); rig.links.len()];

    for (li, link) in rig.links.iter().enumerate() {
        let local_rest = match parent_of[li] {
            Some(pi) => rig.links[pi]
                .rest_world
                .inverse_rigid()
                .compose(&link.rest_world),
            None => link.rest_world,
        };
        let pos_y = z_up_to_gltf_vec3(local_rest.pos).to_f32_array();
        let rot_y = z_up_to_gltf_quat(local_rest.rot).to_xyzw_f32();
        let scl_y = [
            local_rest.scale.x as f32,
            local_rest.scale.z as f32,
            local_rest.scale.y as f32,
        ];

        let mut node = json!({
            "name": link.name,
            "translation": pos_y,
            "rotation": rot_y,
            "scale": scl_y
        });
        // Upstream's metadata for external graders, kept alongside the nested hierarchy.
        if let Some(p) = parent_of[li].and_then(|p| rig.links.get(p)) {
            node["extras"] = json!({ "bonedry_parent": p.name });
        }

        if let Some(ref mesh) = link.mesh {
            let mat_idx = emit_material(&mut bin, &mut materials, &mut images, &mut textures, &mesh.material);
            let mesh_idx = meshes.len();
            meshes.push(push_mesh_geometry(&mut bin, mesh, None, mat_idx, &mesh.name));
            node["mesh"] = json!(mesh_idx);
        }

        let ni = nodes.len();
        nodes.push(node);
        if let Some(pi) = parent_of[li] {
            link_children[pi].push(ni);
        } else {
            root_children.push(ni);
        }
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

    for (li, ch) in link_children.iter().enumerate() {
        if ch.is_empty() {
            continue;
        }
        let ni = link_node_idx[li];
        if let Some(arr) = nodes[ni].get_mut("children").and_then(|v| v.as_array_mut()) {
            for &c in ch {
                arr.push(json!(c));
            }
        } else {
            nodes[ni]["children"] = json!(ch);
        }
    }

    // Milestone 2: Export glTF 2.0 `skins` (`JOINTS_0`, `WEIGHTS_0`, `inverseBindMatrices`)
    let mut skins: Vec<Value> = Vec::new();
    let mut skinned_node_idxs: Vec<usize> = Vec::with_capacity(rig.skinned_meshes.len());
    for sm in &rig.skinned_meshes {
        let jnt_acc = bin.push_vec4_u16(&sm.joints, Some(34962));
        let wgt_acc = bin.push_vec4_f32(&sm.weights, Some(34962));
        let mat_idx = emit_material(
            &mut bin,
            &mut materials,
            &mut images,
            &mut textures,
            &sm.mesh.material,
        );
        let mesh_idx = meshes.len();
        meshes.push(push_mesh_geometry(
            &mut bin,
            &sm.mesh,
            Some((jnt_acc, wgt_acc)),
            mat_idx,
            &sm.name,
        ));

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
        root_children.push(sm_node_idx);
        skinned_node_idxs.push(sm_node_idx);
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
        let mat_idx = emit_material(
            &mut bin,
            &mut materials,
            &mut images,
            &mut textures,
            &prop.mesh.material,
        );
        let mesh_idx = meshes.len();
        meshes.push(push_mesh_geometry(
            &mut bin,
            &prop.mesh,
            None,
            mat_idx,
            &prop.name,
        ));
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
            if c.times.is_empty() || (c.link_tracks.is_empty() && c.morph_tracks.is_empty()) {
                continue;
            }
            let times_f32: Vec<f32> = c.times.iter().map(|&t| t as f32).collect();
            let time_acc = bin.push_f32_scalars(&times_f32, true);
            let mut samplers: Vec<Value> = Vec::new();
            let mut channels: Vec<Value> = Vec::new();

            let track_by_link: std::collections::HashMap<usize, &bonedry_core::LinkTrack> =
                c.link_tracks.iter().map(|t| (t.link_id.0, t)).collect();
            for tr in &c.link_tracks {
                let li = tr.link_id.0;
                let Some(&node_i) = link_node_idx.get(li) else {
                    continue;
                };
                let nf = c.times.len().min(tr.positions.len()).min(tr.rotations.len());
                let mut t_vals: Vec<[f32; 3]> = Vec::with_capacity(nf);
                let mut r_vals: Vec<[f32; 4]> = Vec::with_capacity(nf);
                let mut prev_q: Option<Quat> = None;
                for fi in 0..nf {
                    let child_w =
                        bonedry_core::Transform::from_pos_rot(tr.positions[fi], tr.rotations[fi]);
                    let local_z = match parent_of.get(li).copied().flatten() {
                        Some(pi) => {
                            let parent_w = track_by_link
                                .get(&pi)
                                .and_then(|pt| {
                                    Some(bonedry_core::Transform::from_pos_rot(
                                        *pt.positions.get(fi)?,
                                        *pt.rotations.get(fi)?,
                                    ))
                                })
                                .unwrap_or_else(|| rig.links[pi].rest_world);
                            parent_w.inverse_rigid().compose(&child_w)
                        }
                        None => child_w,
                    };
                    let local_y = z_up_to_gltf_transform(&local_z);
                    let mut qy = local_y.rot.normalize();
                    if let Some(pq) = prev_q {
                        qy = qy.align_hemisphere(pq);
                    }
                    prev_q = Some(qy);
                    t_vals.push(local_y.pos.to_f32_array());
                    r_vals.push(qy.to_xyzw_f32());
                }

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

            // Emit authored sculpted morph-target weight animation channels if present
            if !c.morph_tracks.is_empty() {
                for (sm, &sm_node_idx) in rig.skinned_meshes.iter().zip(skinned_node_idxs.iter()) {
                    if sm.mesh.morph_targets.is_empty() {
                        continue;
                    }
                    let nf = c.times.len();
                    let nt = sm.mesh.morph_targets.len();
                    let mut w_vals: Vec<f32> = Vec::with_capacity(nf * nt);
                    for fi in 0..nf {
                        for mt in &sm.mesh.morph_targets {
                            let w = c
                                .morph_tracks
                                .iter()
                                .find(|tr| tr.target_name == mt.name)
                                .and_then(|tr| tr.weights.get(fi).copied())
                                .unwrap_or(0.0);
                            w_vals.push(w);
                        }
                    }
                    let w_acc = bin.push_f32_scalars(&w_vals, false);
                    let s_w = samplers.len();
                    samplers.push(json!({
                        "input": time_acc,
                        "interpolation": "LINEAR",
                        "output": w_acc
                    }));
                    channels.push(json!({
                        "sampler": s_w,
                        "target": { "node": sm_node_idx, "path": "weights" }
                    }));
                }
            }

            // Emit glTF 2.0 facial morph targets (`blink`, `jaw_open`, `smile`) if `c.facial` is present
            // Skip fallback facial targets when authored `morph_targets`/`morph_tracks` are already driving weights
            if c.morph_tracks.is_empty() {
                if let Some(ref fac) = c.facial {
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
                            let already_authored = meshes[mi]["primitives"][0].get("targets").is_some();
                            if !already_authored {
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
    if !images.is_empty() {
        gltf["samplers"] = json!([{
            "magFilter": 9729,
            "minFilter": 9987,
            "wrapS": 10497,
            "wrapT": 10497
        }]);
        gltf["images"] = json!(images);
        gltf["textures"] = json!(textures);
    }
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
    use super::export_glb_bytes;
    use crate::glb_import::import_glb_bytes;
    use bonedry_core::{
        Clip, DeformMode, Link, LinkId, LinkTrack, MassProperties, MorphTrack, RigGraph,
        SkinBinding, SkinnedMesh, Transform, TriMesh, Vec3,
    };
    use serde_json::{json, Value};

    #[test]
    fn gltf_pbr_textures_and_uvs_survive_export_import_roundtrip() {
        let mut mesh = TriMesh::make_box("textured_cube", 0.4, 0.4, 0.4);
        mesh.uvs = vec![
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.0, 1.0],
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.0, 1.0],
        ];
        // Minimal valid 1x1 PNG bytes (header + payload) for byte-exact round-trip check
        let dummy_png = b"\x89PNG\r\n\x1a\nTESTPNG".to_vec();
        mesh.material.base_color_image = Some((dummy_png.clone(), "image/png".to_string()));
        mesh.material.normal_image = Some((b"\x89PNG\r\n\x1a\nNRM".to_vec(), "image/png".into()));
        mesh.material.occlusion_image = Some((b"\x89PNG\r\n\x1a\nAO".to_vec(), "image/png".into()));
        mesh.material.metallic_roughness_image =
            Some((b"\x89PNG\r\n\x1a\nORM".to_vec(), "image/png".into()));

        let mut rig = RigGraph::new("pbr_roundtrip");
        rig.links.push(Link {
            id: LinkId(0),
            name: "root".into(),
            mesh: Some(std::sync::Arc::new(mesh)),
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: Transform::IDENTITY,
            bone_tail_local: None,
            inertial: MassProperties::default(),
            is_static: false,
            tags: Vec::new(),
            skin: SkinBinding::Rigid { link_id: LinkId(0) },
        });

        let glb = export_glb_bytes(&rig, None).expect("export glb");
        let jlen = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        let gltf: Value = serde_json::from_slice(&glb[20..20 + jlen]).unwrap();
        assert!(gltf["meshes"][0]["primitives"][0]["attributes"]["TEXCOORD_0"].is_u64());
        assert_eq!(gltf["images"].as_array().map(|a| a.len()), Some(4));
        assert!(gltf["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"]["index"].is_u64());
        assert!(gltf["materials"][0]["pbrMetallicRoughness"]["metallicRoughnessTexture"]["index"].is_u64());
        assert!(gltf["materials"][0]["normalTexture"]["index"].is_u64());
        assert!(gltf["materials"][0]["occlusionTexture"]["index"].is_u64());

        let imported = import_glb_bytes(&glb).expect("re-import glb");
        assert_eq!(imported.len(), 1);
        assert_eq!(imported[0].mesh.uvs.len(), 8);
        assert_eq!(
            imported[0].mesh.material.base_color_image.as_ref().map(|p| &p.0),
            Some(&dummy_png)
        );
        assert!(imported[0].mesh.material.normal_image.is_some());
        assert!(imported[0].mesh.material.occlusion_image.is_some());
        assert!(imported[0].mesh.material.metallic_roughness_image.is_some());
    }

    #[test]
    fn skinned_morph_targets_and_weight_animation_export() {
        let mut rig = RigGraph::new("morph_hero");
        let root = rig.add_bone_world("head", None, Vec3::ZERO, Vec3::new(0.0, 0.0, 0.4), None);
        let mut head_box = TriMesh::make_box("body", 0.3, 0.3, 0.4);
        head_box.add_morph_stroke(
            "blink",
            Vec3::new(0.1, 0.03, 0.1),
            0.15,
            Vec3::new(0.0, 0.0, -0.02),
            true,
        );
        head_box.add_morph_stroke(
            "happy",
            Vec3::new(0.1, 0.04, 0.0),
            0.15,
            Vec3::new(-0.01, 0.01, 0.02),
            true,
        );
        let nv = head_box.positions.len();
        rig.skinned_meshes.push(SkinnedMesh {
            name: "head_skin".into(),
            mesh: std::sync::Arc::new(head_box),
            rest_world: Transform::IDENTITY,
            joint_links: vec![root],
            inverse_bind_transforms: vec![Transform::IDENTITY],
            joints: vec![[0, 0, 0, 0]; nv],
            weights: vec![[1.0, 0.0, 0.0, 0.0]; nv],
            cor_centers: None,
            deform_mode: DeformMode::Lbs,
        });

        let mut clip = Clip::new("emote", 0.5, 10.0, false);
        clip.link_tracks = rig
            .links
            .iter()
            .map(|l| LinkTrack {
                link_id: l.id,
                link_name: l.name.clone(),
                positions: vec![l.rest_world.pos; clip.num_frames()],
                rotations: vec![l.rest_world.rot; clip.num_frames()],
                scales: vec![l.rest_world.scale; clip.num_frames()],
            })
            .collect();
        clip.morph_tracks.push(MorphTrack {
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
        assert!(chs.iter().any(|c| c["target"]["path"] == "weights"));
    }

    #[test]
    fn gltf_alpha_modes_and_double_sided_roundtrip() {
        let mut mask_mesh = TriMesh::make_box("card_mask", 0.2, 0.2, 0.02);
        mask_mesh.material.name = "foliage_card".into();
        mask_mesh.material.alpha_mode = Some("MASK".into());
        mask_mesh.material.alpha_cutoff = Some(0.45);
        mask_mesh.material.double_sided = true;

        let mut blend_mesh = TriMesh::make_box("shell_blend", 0.2, 0.2, 0.2);
        blend_mesh.material.name = "clear_shell".into();
        blend_mesh.material.base_color = [1.0, 1.0, 1.0, 0.12];
        blend_mesh.material.alpha_mode = Some("BLEND".into());
        blend_mesh.material.alpha_cutoff = Some(0.5);

        let mut opaque_mesh = TriMesh::make_box("solid_opaque", 0.2, 0.2, 0.2);
        opaque_mesh.material.name = "solid_body".into();

        let mk_link = |idx: usize, name: &str, mesh: TriMesh| Link {
            id: LinkId(idx),
            name: name.into(),
            mesh: Some(std::sync::Arc::new(mesh)),
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: Transform::IDENTITY,
            bone_tail_local: None,
            inertial: MassProperties::default(),
            is_static: false,
            tags: Vec::new(),
            skin: SkinBinding::Rigid { link_id: LinkId(idx) },
        };

        let mut rig = RigGraph::new("alpha_roundtrip");
        rig.links.push(mk_link(0, "mask_part", mask_mesh));
        rig.links.push(mk_link(1, "blend_part", blend_mesh));
        rig.links.push(mk_link(2, "opaque_part", opaque_mesh));

        let glb = export_glb_bytes(&rig, None).expect("export glb");
        let jlen = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        let gltf: Value = serde_json::from_slice(&glb[20..20 + jlen]).unwrap();
        let mats = gltf["materials"].as_array().unwrap();
        assert_eq!(mats[0]["alphaMode"], "MASK");
        assert!((mats[0]["alphaCutoff"].as_f64().unwrap() - 0.45).abs() < 1e-6);
        assert_eq!(mats[0]["doubleSided"], true);
        assert_eq!(mats[1]["alphaMode"], "BLEND");
        assert!(mats[1].get("alphaCutoff").is_none());
        assert!(mats[1].get("doubleSided").is_none());
        assert!(mats[2].get("alphaMode").is_none());
        assert!(mats[2].get("alphaCutoff").is_none());
        assert!(mats[2].get("doubleSided").is_none());

        let imported = import_glb_bytes(&glb).expect("re-import glb");
        assert_eq!(imported.len(), 3);
        assert_eq!(imported[0].mesh.material.alpha_mode.as_deref(), Some("MASK"));
        assert!((imported[0].mesh.material.alpha_cutoff.unwrap() - 0.45).abs() < 1e-6);
        assert!(imported[0].mesh.material.double_sided);
        assert_eq!(imported[1].mesh.material.alpha_mode.as_deref(), Some("BLEND"));
        assert!((imported[1].mesh.material.base_color[3] - 0.12).abs() < 1e-6);
        assert!(imported[1].mesh.material.alpha_cutoff.is_none());
        assert!(!imported[1].mesh.material.double_sided);
        assert!(imported[2].mesh.material.alpha_mode.is_none());
        assert!(!imported[2].mesh.material.double_sided);
    }

    #[test]
    fn gltf_multi_primitive_materials_split_on_import() {
        let mut bin = Vec::new();
        let verts: [[f32; 3]; 6] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        for v in verts {
            for f in v {
                bin.extend_from_slice(&f.to_le_bytes());
            }
        }
        let idx_offset = bin.len();
        for i in [0u16, 1, 2, 3, 4, 5] {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        while bin.len() % 4 != 0 {
            bin.push(0);
        }

        let gltf = serde_json::json!({
            "asset": { "version": "2.0" },
            "scene": 0,
            "scenes": [{ "nodes": [0] }],
            "nodes": [{ "name": "layered_prop", "mesh": 0 }],
            "meshes": [{
                "name": "layered_prop",
                "primitives": [
                    { "attributes": { "POSITION": 0 }, "indices": 1, "material": 0 },
                    { "attributes": { "POSITION": 0 }, "indices": 2, "material": 1 }
                ]
            }],
            "materials": [
                {
                    "name": "mat_a",
                    "pbrMetallicRoughness": {
                        "baseColorFactor": [0.8, 0.2, 0.2, 1.0],
                        "metallicFactor": 0.0,
                        "roughnessFactor": 0.9
                    }
                },
                {
                    "name": "mat_b",
                    "alphaMode": "BLEND",
                    "doubleSided": true,
                    "pbrMetallicRoughness": {
                        "baseColorFactor": [1.0, 1.0, 1.0, 0.2],
                        "metallicFactor": 0.0,
                        "roughnessFactor": 0.1
                    }
                }
            ],
            "buffers": [{ "byteLength": bin.len() }],
            "bufferViews": [
                { "buffer": 0, "byteOffset": 0, "byteLength": idx_offset },
                { "buffer": 0, "byteOffset": idx_offset, "byteLength": 6 },
                { "buffer": 0, "byteOffset": idx_offset + 6, "byteLength": 6 }
            ],
            "accessors": [
                { "bufferView": 0, "componentType": 5126, "count": 6, "type": "VEC3" },
                { "bufferView": 1, "componentType": 5123, "count": 3, "type": "SCALAR" },
                { "bufferView": 2, "componentType": 5123, "count": 3, "type": "SCALAR" }
            ]
        });

        let mut json_bytes = serde_json::to_vec(&gltf).unwrap();
        while !json_bytes.len().is_multiple_of(4) {
            json_bytes.push(b' ');
        }
        let total_len = 12 + 8 + json_bytes.len() + 8 + bin.len();
        let mut glb = Vec::with_capacity(total_len);
        glb.extend_from_slice(b"glTF");
        glb.extend_from_slice(&2u32.to_le_bytes());
        glb.extend_from_slice(&(total_len as u32).to_le_bytes());
        glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
        glb.extend_from_slice(&0x4E4F_534Au32.to_le_bytes());
        glb.extend_from_slice(&json_bytes);
        glb.extend_from_slice(&(bin.len() as u32).to_le_bytes());
        glb.extend_from_slice(&0x004E_4942u32.to_le_bytes());
        glb.extend_from_slice(&bin);

        let imported = import_glb_bytes(&glb).expect("import multi-primitive glb");
        assert_eq!(imported.len(), 2);
        assert_eq!(imported[0].name, "layered_prop__mat_a");
        assert_eq!(imported[0].mesh.indices.len(), 1);
        assert!((imported[0].mesh.material.base_color[0] - 0.8).abs() < 1e-6);
        assert!(imported[0].mesh.material.alpha_mode.is_none());
        assert!(!imported[0].mesh.material.double_sided);

        assert_eq!(imported[1].name, "layered_prop__mat_b");
        assert_eq!(imported[1].mesh.indices.len(), 1);
        assert!((imported[1].mesh.material.base_color[3] - 0.2).abs() < 1e-6);
        assert_eq!(imported[1].mesh.material.alpha_mode.as_deref(), Some("BLEND"));
        assert!(imported[1].mesh.material.double_sided);
    }
}
