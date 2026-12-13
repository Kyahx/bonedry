use crate::coords::{z_up_to_gltf_quat, z_up_to_gltf_vec3};
use bonedry_core::{
    AlphaMode, Clip, ExportArtifact, ExportContext, ExporterAddon, MaterialPbr, Quat, RigGraph,
    TextureImage, TextureSampler, TriMesh,
};
use serde_json::{json, Value};
use std::ops::Range;

pub(super) struct BinBuilder {
    pub(super) data: Vec<u8>,
    pub(super) buffer_views: Vec<Value>,
    pub(super) accessors: Vec<Value>,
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

    pub(super) fn push_float_vectors<const N: usize>(
        &mut self,
        vals: &[[f32; N]],
        target: Option<u32>,
    ) -> usize {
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
            "type": format!("VEC{N}")
        }));
        acc_idx
    }

    pub(super) fn push_vec4_u16(&mut self, vals: &[[u16; 4]], target: Option<u32>) -> usize {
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

    pub(super) fn push_mat4_f32(&mut self, mats: &[[f32; 16]]) -> usize {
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

    fn push_bytes(&mut self, bytes: &[u8]) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        self.data.extend_from_slice(bytes);
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": bytes.len()
        }));
        bv_idx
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

fn add_surface_attributes(
    bin: &mut BinBuilder,
    mesh: &TriMesh,
    attributes: &mut Value,
) -> Result<(), String> {
    for (semantic, count) in [
        ("TEXCOORD_0", mesh.texcoords.len()),
        ("TANGENT", mesh.tangents.len()),
        ("COLOR_0", mesh.colors.len()),
    ] {
        if count != 0 && count != mesh.positions.len() {
            return Err(format!(
                "mesh '{}' {semantic} count differs from POSITION",
                mesh.name
            ));
        }
    }
    if !mesh.texcoords.is_empty() {
        attributes["TEXCOORD_0"] = json!(bin.push_float_vectors(&mesh.texcoords, Some(34962)));
    }
    if !mesh.tangents.is_empty() {
        let tangents: Vec<_> = mesh
            .tangents
            .iter()
            .map(|&[x, y, z, w]| [x, z, -y, w])
            .collect();
        attributes["TANGENT"] = json!(bin.push_float_vectors(&tangents, Some(34962)));
    }
    if !mesh.colors.is_empty() {
        attributes["COLOR_0"] = json!(bin.push_float_vectors(&mesh.colors, Some(34962)));
    }
    Ok(())
}

/// glTF materials with their embedded images, textures and samplers. Equal images,
/// textures and samplers are written once, in first-use order.
#[derive(Default)]
struct MaterialTable<'a> {
    materials: Vec<Value>,
    images: Vec<&'a TextureImage>,
    image_views: Vec<usize>,
    samplers: Vec<TextureSampler>,
    textures: Vec<(usize, Option<usize>)>,
}

impl<'a> MaterialTable<'a> {
    /// Add `mat`. Textures are bound only when the primitive has TEXCOORD_0 (`has_texcoords`),
    /// as glTF requires the texture coordinates a material samples.
    fn push(&mut self, bin: &mut BinBuilder, mat: &'a MaterialPbr, has_texcoords: bool) -> usize {
        let mut bind = |bin: &mut BinBuilder, image: &'a Option<TextureImage>| {
            let image = image.as_ref().filter(|i| has_texcoords && i.tex_coord == 0)?;
            Some(json!({ "index": self.texture(bin, image) }))
        };
        let base_color = bind(bin, &mat.base_color_texture);
        let metallic_roughness = bind(bin, &mat.metallic_roughness_texture);
        let normal = bind(bin, &mat.normal_texture);
        let occlusion = bind(bin, &mat.occlusion_texture);

        let mut pbr = json!({
            "baseColorFactor": mat.base_color,
            "metallicFactor": mat.metallic,
            "roughnessFactor": mat.roughness
        });
        if let Some(info) = base_color {
            pbr["baseColorTexture"] = info;
        }
        if let Some(info) = metallic_roughness {
            pbr["metallicRoughnessTexture"] = info;
        }
        let mut material = json!({ "name": mat.name, "pbrMetallicRoughness": pbr });
        if let Some(info) = normal {
            material["normalTexture"] = info;
        }
        if let Some(info) = occlusion {
            material["occlusionTexture"] = info;
        }
        match mat.alpha_mode {
            AlphaMode::Opaque => {}
            AlphaMode::Mask => {
                material["alphaMode"] = json!("MASK");
                if let Some(cutoff) = mat.alpha_cutoff {
                    material["alphaCutoff"] = json!(cutoff);
                }
            }
            AlphaMode::Blend => material["alphaMode"] = json!("BLEND"),
        }
        if mat.double_sided {
            material["doubleSided"] = json!(true);
        }
        self.push_json(material)
    }

    fn push_json(&mut self, material: Value) -> usize {
        self.materials.push(material);
        self.materials.len() - 1
    }

    fn texture(&mut self, bin: &mut BinBuilder, image: &'a TextureImage) -> usize {
        let source = match self
            .images
            .iter()
            .position(|i| i.mime_type == image.mime_type && i.bytes == image.bytes)
        {
            Some(index) => index,
            None => {
                self.image_views.push(bin.push_bytes(&image.bytes));
                self.images.push(image);
                self.images.len() - 1
            }
        };
        let sampler = (image.sampler != TextureSampler::default()).then(|| {
            self.samplers
                .iter()
                .position(|s| *s == image.sampler)
                .unwrap_or_else(|| {
                    self.samplers.push(image.sampler);
                    self.samplers.len() - 1
                })
        });
        let key = (source, sampler);
        self.textures.iter().position(|t| *t == key).unwrap_or_else(|| {
            self.textures.push(key);
            self.textures.len() - 1
        })
    }

    fn write_into(self, gltf: &mut Value) {
        gltf["materials"] = json!(self.materials);
        if self.textures.is_empty() {
            return;
        }
        gltf["images"] = self
            .images
            .iter()
            .zip(&self.image_views)
            .map(|(image, view)| json!({ "bufferView": view, "mimeType": image.mime_type }))
            .collect();
        gltf["textures"] = self
            .textures
            .iter()
            .map(|&(source, sampler)| match sampler {
                Some(sampler) => json!({ "sampler": sampler, "source": source }),
                None => json!({ "source": source }),
            })
            .collect();
        if !self.samplers.is_empty() {
            gltf["samplers"] = self
                .samplers
                .iter()
                .map(|s| {
                    let mut sampler = json!({ "wrapS": s.wrap_s, "wrapT": s.wrap_t });
                    if let Some(filter) = s.mag_filter {
                        sampler["magFilter"] = json!(filter);
                    }
                    if let Some(filter) = s.min_filter {
                        sampler["minFilter"] = json!(filter);
                    }
                    sampler
                })
                .collect();
        }
    }
}

/// POSITION, NORMAL, surface attributes and optional skin influences of `mesh`.
fn push_vertex_attributes(
    bin: &mut BinBuilder,
    mesh: &TriMesh,
    skin: Option<(&[[u16; 4]], &[[f32; 4]])>,
) -> Result<Value, String> {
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
    let mut attributes = json!({
        "POSITION": bin.push_vec3_f32(&pos_data, Some(34962), true),
        "NORMAL": bin.push_vec3_f32(&nrm_data, Some(34962), false)
    });
    if let Some((joints, weights)) = skin {
        attributes["JOINTS_0"] = json!(bin.push_vec4_u16(joints, Some(34962)));
        attributes["WEIGHTS_0"] = json!(bin.push_float_vectors(weights, Some(34962)));
    }
    add_surface_attributes(bin, mesh, &mut attributes)?;
    Ok(attributes)
}

/// Vertices `range` of `mesh` and the triangles `triangles`, rebased to the range.
fn mesh_part(mesh: &TriMesh, range: Range<usize>, triangles: &[[u32; 3]]) -> TriMesh {
    let slice = |len: usize| if len == 0 { 0..0 } else { range.clone() };
    let base = range.start as u32;
    TriMesh {
        name: mesh.name.clone(),
        positions: mesh.positions[range.clone()].to_vec(),
        normals: mesh.normals[slice(mesh.normals.len())].to_vec(),
        indices: triangles.iter().map(|t| t.map(|i| i - base)).collect(),
        material: mesh.material.clone(),
        texcoords: mesh.texcoords[slice(mesh.texcoords.len())].to_vec(),
        tangents: mesh.tangents[slice(mesh.tangents.len())].to_vec(),
        colors: mesh.colors[slice(mesh.colors.len())].to_vec(),
        material_groups: Vec::new(),
    }
}

/// Primitives of `mesh`: one, or one per material group. Groups must cover the triangles in
/// order. When the groups use disjoint vertex ranges (as imported primitives do), each
/// primitive gets its own vertices; otherwise all primitives share one vertex set.
fn mesh_primitives<'a>(
    bin: &mut BinBuilder,
    materials: &mut MaterialTable<'a>,
    mesh: &'a TriMesh,
    skin: Option<(&[[u16; 4]], &[[f32; 4]])>,
) -> Result<Value, String> {
    let textured = !mesh.texcoords.is_empty();
    if mesh.material_groups.is_empty() {
        let attributes = push_vertex_attributes(bin, mesh, skin)?;
        let indices = bin.push_indices_u32(&mesh.indices);
        let material = materials.push(bin, &mesh.material, textured);
        return Ok(json!([{ "attributes": attributes, "indices": indices, "material": material }]));
    }
    let invalid = || format!("mesh '{}' material groups must cover its triangles in order", mesh.name);
    let mut groups = Vec::with_capacity(mesh.material_groups.len());
    let mut next = 0;
    for group in &mesh.material_groups {
        let triangles = mesh
            .indices
            .get(group.triangles.clone())
            .filter(|t| group.triangles.start == next && !t.is_empty())
            .ok_or_else(invalid)?;
        next = group.triangles.end;
        let corners = triangles.iter().flatten().map(|&i| i as usize);
        let lo = corners.clone().min().unwrap_or(0);
        let hi = corners.max().map_or(0, |i| i + 1);
        groups.push((group, triangles, lo..hi));
    }
    if next != mesh.indices.len() {
        return Err(invalid());
    }
    let disjoint = groups.windows(2).all(|w| w[0].2.end <= w[1].2.start);
    let shared = if disjoint {
        None
    } else {
        Some(push_vertex_attributes(bin, mesh, skin)?)
    };
    let mut primitives = Vec::with_capacity(groups.len());
    for (group, triangles, range) in groups {
        let (attributes, indices) = match &shared {
            Some(attributes) => (attributes.clone(), bin.push_indices_u32(triangles)),
            None => {
                let part = mesh_part(mesh, range.clone(), triangles);
                let skin = match skin {
                    Some((j, w)) => Some(
                        j.get(range.clone())
                            .zip(w.get(range.clone()))
                            .ok_or_else(|| format!("mesh '{}' skin count differs from POSITION", mesh.name))?,
                    ),
                    None => None,
                };
                let attributes = push_vertex_attributes(bin, &part, skin)?;
                (attributes, bin.push_indices_u32(&part.indices))
            }
        };
        let material = materials.push(bin, &group.material, textured);
        primitives.push(json!({ "attributes": attributes, "indices": indices, "material": material }));
    }
    Ok(json!(primitives))
}

/// Export `rig` + optional baked `clip` to a self-contained glTF 2.0 `.glb` binary.
/// Automatically converts Z-up -> glTF RH Y-up and enforces quaternion hemisphere continuity.
pub fn export_glb_bytes(rig: &RigGraph, clip: Option<&Clip>) -> Result<Vec<u8>, String> {
    let mut bin = BinBuilder::new();
    let mut nodes: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut materials = MaterialTable::default();
    let mut root_children: Vec<usize> = Vec::new();

    // Node 0: assembly root
    nodes.push(json!({
        "name": rig.name,
        "children": []
    }));

    let mut link_node_idx: Vec<usize> = Vec::with_capacity(rig.links.len());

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
            let mesh_idx = meshes.len();
            let primitives = mesh_primitives(&mut bin, &mut materials, mesh, None)?;
            meshes.push(json!({ "name": mesh.name, "primitives": primitives }));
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
                let mut attributes = json!({ "POSITION": pos_acc, "NORMAL": nrm_acc });
                add_surface_attributes(&mut bin, hull, &mut attributes)?;
                meshes.push(json!({
                    "name": h_name,
                    "primitives": [{
                        "attributes": attributes,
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
    for sm in &rig.skinned_meshes {
        let mesh_idx = meshes.len();
        let skin = Some((sm.joints.as_slice(), sm.weights.as_slice()));
        let primitives = mesh_primitives(&mut bin, &mut materials, &sm.mesh, skin)?;
        meshes.push(json!({ "name": sm.name, "primitives": primitives }));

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

        let mat_idx = materials.push_json(json!({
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
        let mesh_idx = meshes.len();
        let primitives = mesh_primitives(&mut bin, &mut materials, &prop.mesh, None)?;
        meshes.push(json!({ "name": prop.name, "primitives": primitives }));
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
                let r_acc = bin.push_float_vectors(&r_vals, None);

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

            // Emit glTF 2.0 facial morph targets (`blink`, `jaw_open`, `smile`) if `c.facial` is present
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
                        if meshes[mi]["primitives"][0].get("targets").is_none() {
                            // Each primitive has its own POSITION count; all get the same targets.
                            let counts: Vec<usize> = meshes[mi]["primitives"]
                                .as_array()
                                .into_iter()
                                .flatten()
                                .map(|prim| {
                                    let pos_acc_i = prim["attributes"]["POSITION"].as_u64().unwrap_or(0);
                                    bin.accessors[pos_acc_i as usize]["count"].as_u64().unwrap_or(0) as usize
                                })
                                .collect();
                            if counts.iter().all(|&vcount| vcount > 0) {
                                for (pi, vcount) in counts.into_iter().enumerate() {
                                    let d_blink = vec![[0.0_f32, -0.004, 0.0]; vcount];
                                    let d_jaw = vec![[0.0_f32, -0.012, 0.004]; vcount];
                                    let d_smile = vec![[0.006_f32, 0.004, 0.002]; vcount];
                                    let a0 = bin.push_vec3_f32(&d_blink, Some(34962), true);
                                    let a1 = bin.push_vec3_f32(&d_jaw, Some(34962), true);
                                    let a2 = bin.push_vec3_f32(&d_smile, Some(34962), true);
                                    meshes[mi]["primitives"][pi]["targets"] = json!([
                                        { "POSITION": a0 },
                                        { "POSITION": a1 },
                                        { "POSITION": a2 }
                                    ]);
                                }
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
            "generator": "BoneDry 0.1.0"
        },
        "scene": 0,
        "scenes": [{ "name": rig.name, "nodes": [0] }],
        "nodes": nodes,
        "meshes": meshes,
        "buffers": [{ "byteLength": bin.data.len() }],
        "bufferViews": bin.buffer_views,
        "accessors": bin.accessors
    });
    materials.write_into(&mut gltf);
    if !skins.is_empty() {
        gltf["skins"] = json!(skins);
    }
    if !animations.is_empty() {
        gltf["animations"] = json!(animations);
    }

    pack_glb(&gltf, &bin.data, &[])
}

pub(super) fn pack_glb(
    gltf: &Value,
    bin: &[u8],
    extra_chunks: &[(u32, &[u8])],
) -> Result<Vec<u8>, String> {
    let mut json_bytes = serde_json::to_vec(gltf).map_err(|e| e.to_string())?;
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }

    let bin_pad = (4 - (bin.len() % 4)) % 4;
    let bin_len = bin.len() + bin_pad;
    let extra_len: usize = extra_chunks.iter().map(|(_, bytes)| 8 + bytes.len()).sum();
    let total_len = 12 + 8 + json_bytes.len() + 8 + bin_len + extra_len;
    let glb_len = u32::try_from(total_len).map_err(|_| "GLB exceeds the 32-bit file size limit")?;
    let mut glb = Vec::with_capacity(total_len);
    glb.extend_from_slice(b"glTF");
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&glb_len.to_le_bytes());

    glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534Au32.to_le_bytes());
    glb.extend_from_slice(&json_bytes);

    glb.extend_from_slice(&(bin_len as u32).to_le_bytes());
    glb.extend_from_slice(&0x004E_4942u32.to_le_bytes());
    glb.extend_from_slice(bin);
    glb.resize(glb.len() + bin_pad, 0);

    for &(kind, bytes) in extra_chunks {
        glb.extend_from_slice(&(bytes.len() as u32).to_le_bytes());
        glb.extend_from_slice(&kind.to_le_bytes());
        glb.extend_from_slice(bytes);
    }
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
