use bonedry_core::{
    AlphaMode, MaterialGroup, MaterialPbr, RigGraph, TextureImage, TextureSampler, TriMesh, Vec3,
};
use bonedry_export::{export_glb_bytes, import_glb_bytes};
use serde_json::Value;
use std::sync::Arc;

fn image(payload: &[u8], mime_type: &str) -> TextureImage {
    TextureImage {
        mime_type: mime_type.into(),
        bytes: payload.to_vec(),
        sampler: TextureSampler::default(),
        tex_coord: 0,
    }
}

fn rig_with(meshes: Vec<TriMesh>) -> RigGraph {
    let mut rig = RigGraph::new("material_rig");
    for (i, mesh) in meshes.into_iter().enumerate() {
        let at = Vec3::new(i as f64, 0., 0.);
        let link = rig.add_bone_world(mesh.name.clone(), None, at, at + Vec3::Z, None);
        rig.links[link.0].mesh = Some(Arc::new(mesh));
    }
    rig
}

fn gltf_json(glb: &[u8]) -> Value {
    let length = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    serde_json::from_slice(&glb[20..20 + length]).unwrap()
}

fn textured_cube() -> TriMesh {
    let mut mesh = TriMesh::make_box("textured_cube", 0.4, 0.4, 0.4);
    mesh.texcoords = (0..mesh.positions.len())
        .map(|i| [(i % 2) as f32, (i / 4) as f32 * 0.5 + 0.25])
        .collect();
    let mut sampler = TextureSampler {
        mag_filter: Some(9728),
        min_filter: Some(9987),
        wrap_s: 33071,
        wrap_t: TextureSampler::REPEAT,
    };
    let orm = image(b"\x89PNG\r\n\x1a\nORM", "image/png");
    mesh.material.base_color_texture = Some(TextureImage {
        sampler,
        ..image(b"\xff\xd8\xff\xe0JPEGALBEDO", "image/jpeg")
    });
    mesh.material.metallic_roughness_texture = Some(orm.clone());
    mesh.material.occlusion_texture = Some(orm);
    sampler.wrap_s = 33648;
    mesh.material.normal_texture = Some(TextureImage {
        sampler,
        ..image(b"\x89PNG\r\n\x1a\nNORMAL", "image/png")
    });
    mesh
}

#[test]
fn pbr_textures_and_texcoords_survive_export_import() {
    let mesh = textured_cube();
    let glb = export_glb_bytes(&rig_with(vec![mesh.clone()]), None).unwrap();
    assert_eq!(glb.len() % 4, 0);

    let doc = gltf_json(&glb);
    let material = &doc["materials"][0];
    let pbr = &material["pbrMetallicRoughness"];
    assert!(doc["meshes"][0]["primitives"][0]["attributes"]["TEXCOORD_0"].is_u64());
    // The occlusion map shares the metallic-roughness image and texture.
    assert_eq!(doc["images"].as_array().unwrap().len(), 3);
    assert_eq!(doc["textures"].as_array().unwrap().len(), 3);
    assert_eq!(
        pbr["metallicRoughnessTexture"]["index"],
        material["occlusionTexture"]["index"]
    );
    assert_eq!(doc["samplers"].as_array().unwrap().len(), 2);
    let orm = pbr["metallicRoughnessTexture"]["index"].as_u64().unwrap() as usize;
    assert!(doc["textures"][orm].get("sampler").is_none());
    for view in doc["bufferViews"].as_array().unwrap() {
        assert_eq!(view["byteOffset"].as_u64().unwrap() % 4, 0);
    }

    let parts = import_glb_bytes(&glb).unwrap();
    assert_eq!(parts.len(), 1);
    let imported = &parts[0].mesh;
    assert_eq!(imported.texcoords, mesh.texcoords);
    assert_eq!(imported.material, mesh.material);

    assert_eq!(export_glb_bytes(&rig_with(vec![mesh]), None).unwrap(), glb);
}

#[test]
fn alpha_modes_and_double_sided_round_trip() {
    let mut mask = TriMesh::make_box("card_mask", 0.2, 0.2, 0.02);
    mask.material.name = "foliage_card".into();
    mask.material.alpha_mode = AlphaMode::Mask;
    mask.material.alpha_cutoff = Some(0.45);
    mask.material.double_sided = true;

    let mut blend = TriMesh::make_box("shell_blend", 0.2, 0.2, 0.2);
    blend.material.name = "clear_shell".into();
    blend.material.base_color = [1., 1., 1., 0.12];
    blend.material.alpha_mode = AlphaMode::Blend;

    let mut opaque = TriMesh::make_box("solid_opaque", 0.2, 0.2, 0.2);
    opaque.material.name = "solid_body".into();

    let glb = export_glb_bytes(&rig_with(vec![mask, blend, opaque]), None).unwrap();
    let doc = gltf_json(&glb);
    let materials = doc["materials"].as_array().unwrap();
    assert_eq!(materials[0]["alphaMode"], "MASK");
    assert!((materials[0]["alphaCutoff"].as_f64().unwrap() - 0.45).abs() < 1e-6);
    assert_eq!(materials[0]["doubleSided"], true);
    assert_eq!(materials[1]["alphaMode"], "BLEND");
    for key in ["alphaCutoff", "doubleSided"] {
        assert!(materials[1].get(key).is_none());
    }
    for key in ["alphaMode", "alphaCutoff", "doubleSided", "images", "textures"] {
        assert!(materials[2].get(key).is_none());
    }
    assert!(doc.get("images").is_none() && doc.get("samplers").is_none());

    let parts = import_glb_bytes(&glb).unwrap();
    let modes: Vec<_> = parts
        .iter()
        .map(|p| &p.mesh.material)
        .map(|m| (m.alpha_mode, m.alpha_cutoff, m.double_sided))
        .collect();
    assert_eq!(
        modes,
        [
            (AlphaMode::Mask, Some(0.45), true),
            (AlphaMode::Blend, None, false),
            (AlphaMode::Opaque, None, false),
        ]
    );
    assert_eq!(parts[1].mesh.material.base_color[3], 0.12);
}

#[test]
fn rejects_unknown_alpha_mode() {
    let mut mesh = TriMesh::make_box("card", 0.2, 0.2, 0.02);
    mesh.material.alpha_mode = AlphaMode::Mask;
    let mut glb = export_glb_bytes(&rig_with(vec![mesh]), None).unwrap();
    let at = glb.windows(6).position(|w| w == b"\"MASK\"").unwrap();
    glb[at + 1..at + 5].copy_from_slice(b"FADE");
    let err = import_glb_bytes(&glb).unwrap_err();
    assert!(err.contains("invalid alphaMode 'FADE'"), "{err}");
}

#[test]
fn legacy_material_json_reads_with_defaults() {
    let legacy = serde_json::json!({
        "name": "old", "base_color": [1.0, 0.5, 0.25, 1.0], "metallic": 0.0, "roughness": 0.5
    });
    let material: MaterialPbr = serde_json::from_value(legacy.clone()).unwrap();
    assert_eq!(material.alpha_mode, AlphaMode::Opaque);
    assert!(!material.double_sided && !material.has_textures());
    assert_eq!(serde_json::to_value(&material).unwrap(), legacy);
}

#[test]
fn textures_bind_only_to_primitives_with_their_texcoords() {
    let mut untextured = textured_cube();
    untextured.name = "no_uvs".into();
    untextured.texcoords.clear();
    let mut second_set = textured_cube();
    second_set.name = "uv_set_1".into();
    for slot in [
        &mut second_set.material.base_color_texture,
        &mut second_set.material.metallic_roughness_texture,
        &mut second_set.material.normal_texture,
        &mut second_set.material.occlusion_texture,
    ] {
        slot.as_mut().unwrap().tex_coord = 1;
    }
    let glb = export_glb_bytes(&rig_with(vec![untextured, second_set]), None).unwrap();
    let doc = gltf_json(&glb);
    for material in doc["materials"].as_array().unwrap() {
        for key in ["normalTexture", "occlusionTexture"] {
            assert!(material.get(key).is_none());
        }
        let pbr = &material["pbrMetallicRoughness"];
        assert!(pbr.get("baseColorTexture").is_none());
        assert!(pbr.get("metallicRoughnessTexture").is_none());
    }
    assert!(doc.get("images").is_none() && doc.get("textures").is_none());
}

#[test]
fn texcoord_set_and_sampler_survive_import() {
    let mut mesh = textured_cube();
    let glb = export_glb_bytes(&rig_with(vec![mesh.clone()]), None).unwrap();
    // Point the normal map at UV set 1 in the file; the importer keeps that choice.
    let mut doc = gltf_json(&glb);
    doc["materials"][0]["normalTexture"]["texCoord"] = 1.into();
    let mut json = serde_json::to_vec(&doc).unwrap();
    json.resize(json.len().next_multiple_of(4), b' ');
    let old_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let mut patched = glb[..12].to_vec();
    patched.extend((json.len() as u32).to_le_bytes());
    patched.extend(b"JSON");
    patched.extend(&json);
    patched.extend(&glb[20 + old_len..]);
    let length = patched.len() as u32;
    patched[8..12].copy_from_slice(&length.to_le_bytes());

    let imported = import_glb_bytes(&patched).unwrap().remove(0).mesh;
    mesh.material.normal_texture.as_mut().unwrap().tex_coord = 1;
    assert_eq!(imported.material, mesh.material);
}

#[test]
fn material_groups_round_trip_as_primitives_of_one_mesh() {
    let mut mesh = TriMesh::make_box("layered_prop", 0.2, 0.2, 0.2);
    mesh.texcoords = vec![[0.5, 0.5]; mesh.positions.len()];
    let split = mesh.indices.len() / 2;
    let mut glass = MaterialPbr {
        name: "glass".into(),
        base_color: [1., 1., 1., 0.2],
        alpha_mode: AlphaMode::Blend,
        double_sided: true,
        ..MaterialPbr::default()
    };
    glass.base_color_texture = Some(image(b"\x89PNG\r\n\x1a\nGLASS", "image/png"));
    mesh.material.name = "frame".into();
    mesh.material_groups = vec![
        MaterialGroup {
            triangles: 0..split,
            material: mesh.material.clone(),
        },
        MaterialGroup {
            triangles: split..mesh.indices.len(),
            material: glass,
        },
    ];

    let glb = export_glb_bytes(&rig_with(vec![mesh.clone()]), None).unwrap();
    let doc = gltf_json(&glb);
    let primitives = doc["meshes"][0]["primitives"].as_array().unwrap();
    assert_eq!(primitives.len(), 2);
    assert_eq!(primitives[0]["attributes"], primitives[1]["attributes"]);

    let parts = import_glb_bytes(&glb).unwrap();
    assert_eq!(parts.len(), 1);
    assert_eq!(parts[0].name, "layered_prop");
    let imported = &parts[0].mesh;
    assert_eq!(imported.material, mesh.material);
    assert_eq!(imported.material_groups, mesh.material_groups);
    // Each primitive reads its own copy of the shared vertices (as PR #16 does), so compare
    // triangle corners rather than vertex indices.
    let corners = |m: &TriMesh| -> Vec<[f32; 3]> {
        let at = |i: u32| m.positions[i as usize].to_f32_array();
        m.indices.iter().flatten().map(|&i| at(i)).collect()
    };
    assert_eq!(corners(imported), corners(&mesh));
    assert_eq!(imported.texcoords.len(), 2 * mesh.texcoords.len());

    // Imported groups own disjoint vertex ranges, so a second round trip is exact.
    let again = export_glb_bytes(&rig_with(vec![imported.clone()]), None).unwrap();
    let doc = gltf_json(&again);
    let primitives = doc["meshes"][0]["primitives"].as_array().unwrap();
    assert_ne!(primitives[0]["attributes"], primitives[1]["attributes"]);
    let twice = import_glb_bytes(&again).unwrap().remove(0).mesh;
    assert_eq!(twice.positions, imported.positions);
    assert_eq!(twice.indices, imported.indices);
    assert_eq!(twice.texcoords, imported.texcoords);
    assert_eq!(twice.material_groups, imported.material_groups);

    mesh.material_groups[1].triangles.start += 1;
    let err = export_glb_bytes(&rig_with(vec![mesh]), None).unwrap_err();
    assert!(err.contains("material groups must cover its triangles in order"), "{err}");
}
