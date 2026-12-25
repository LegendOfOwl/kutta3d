use glam::{Mat4, Vec3, vec3};
use k3d_geom::mesh::{Material, TriMesh};
use k3d_geom::scene::{BakeCache, DomainParams, EmbeddedMesh, Key, Object, Pose, Scene, Shape, SurfaceFlow};
use k3d_geom::rotor::RotorParams;
use k3d_geom::wing::{Control, WingParams};
use k3d_geom::{afoil, mesh, presets, profile::Profile, svg, wing};
use std::path::Path;

fn data(name: &str) -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(name)
}

/// Rear-most vertex of a part in world space, and the same vertex at rest.
fn trailing(mesh: &TriMesh, m: Mat4) -> (Vec3, Vec3) {
    let p = *mesh.pos.iter().max_by(|a, b| a.x.total_cmp(&b.x)).unwrap();
    (m.transform_point3(p), p)
}

#[test]
fn hinge_and_alpha_signs() {
    let mut scene = presets::get("wing").unwrap();
    scene.objects[0].ctl = vec![20.0, 20.0];
    let parts = scene.build(0.05, &mut BakeCache::default());
    let names: Vec<&str> = parts.iter().map(|p| p.name.as_str()).collect();
    assert_eq!(names, ["wing wing", "wing flap R", "wing flap L", "wing aileron R", "wing aileron L"]);
    let world = scene.transforms(0.0, 0.0, 0.0, Vec3::ZERO);
    assert_eq!(world.len(), parts.len());
    let moved: Vec<f32> = (1..5).map(|i| trailing(&parts[i].mesh, world[i])).map(|(w, r)| w.y - r.y).collect();
    assert!(moved[0] < -0.03 && moved[1] < -0.03, "flaps go down: {moved:?}");
    assert!(moved[2] < -0.03 && moved[3] > 0.03, "ailerons oppose: {moved:?}");
    assert!(!scene.is_symmetric(0.0));
    scene.objects[0].ctl = vec![20.0, 0.0];
    assert!(scene.is_symmetric(0.0) && !scene.is_symmetric(3.0));

    let up = scene.transforms(0.0, 10.0, 0.0, Vec3::ZERO)[0];
    assert!(up.transform_point3(vec3(-0.25, 0.0, 0.0)).y > 0.0, "nose up");
    assert!(up.transform_point3(vec3(0.75, 0.0, 0.0)).y < 0.0, "tail down");
}

#[test]
fn poses_follow_keys() {
    let mut o = Object::new("w", Shape::Wing(WingParams::default()));
    let key = |t, x, deg, smooth| Key { t, pose: Pose::at(vec3(x, 0.0, 0.0)), ctl: vec![deg], smooth };
    o.set_key(key(2.0, 2.0, 30.0, false));
    o.set_key(key(0.0, 0.0, 0.0, true));
    assert_eq!(o.set_key(key(2.0005, 2.0, 40.0, false)), 1);
    assert_eq!(o.keys.len(), 2);
    assert_eq!(o.pose_at(-1.0).1, [0.0, 0.0]);
    assert_eq!(o.pose_at(9.0).1, [40.0, 0.0]);
    let (p, c) = o.pose_at(0.5005);
    assert!((p.pos.x - 2.0 * 0.15625).abs() < 2e-3 && (c[0] - 40.0 * 0.15625).abs() < 0.05, "{p:?} {c:?}");
    assert!(o.delete_key(0.0) && !o.delete_key(0.0));
}

#[test]
fn nearby_keys_replace_the_nearest_and_load_in_order() {
    let mut o = Object::default();
    for t in [0.0, 0.0011, 0.0006, 0.0014] {
        o.set_key(Key { t, pose: Pose::at(Vec3::X * t), ..Default::default() });
    }
    assert_eq!(o.keys.iter().map(|k| k.t).collect::<Vec<_>>(), [0.0, 0.0014]);
    o.keys.reverse();
    let s = Scene { objects: vec![o], ..Default::default() };
    let loaded = Scene::from_json(&s.to_json()).unwrap();
    assert_eq!(loaded.objects[0].pose_at(0.0007).0.pos.x, 0.0007);
}

#[test]
fn every_preset_builds_and_round_trips() {
    for name in presets::NAMES {
        let s = presets::get(name).unwrap();
        for o in &s.objects {
            for p in o.build_meshes() {
                assert!(p.mesh.open_edge_fraction() < 1e-3, "{name} {} {}: {}", o.name, p.name, p.mesh.open_edge_fraction());
                assert!(p.mesh.volume() > 0.0, "{name} {}", p.name);
            }
        }
        // A thin control has no interior on a grid coarser than itself.
        let parts = s.build(if name == "delta" { 0.015 } else { 0.04 }, &mut BakeCache::default());
        assert_eq!(parts.len(), s.part_count());
        let solid = |p: &&k3d_geom::types::Part| s.objects[p.object].shape.is_solid();
        assert!(parts.iter().filter(solid).all(|p| p.sdf.data.iter().any(|d| *d < 0.0)), "{name}: a part has no inside");
        assert_eq!(Scene::from_json(&s.to_json()).unwrap(), s, "{name}");
    }
    assert!(presets::get("nope").is_none());
    for name in ["wing", "delta", "winglet", "airliner", "car", "sphere", "cylinder", "neko", "flap_demo"] {
        assert!(presets::get(name).unwrap().is_symmetric(0.0), "{name}");
    }
    for name in ["propeller", "propeller_wing", "helicopter"] {
        // The swirl has no mirror image.
        assert!(!presets::get(name).unwrap().is_symmetric(0.0), "{name}");
    }
}

#[test]
fn cache_rebakes_only_what_changed() {
    let mut s = presets::get("car").unwrap();
    let mut c = BakeCache::default();
    let a = s.build(0.02, &mut c);
    assert_eq!(c.baked, 2, "body plus one shared wheel");
    s.objects[0].base.pos.x = 1.0;
    s.objects[0].base.scale = 1.1;
    s.objects[1].color = [1.0, 0.0, 0.0];
    let b = s.build(0.02, &mut c);
    assert_eq!(c.baked, 0);
    assert!(std::sync::Arc::ptr_eq(&a[0].sdf, &b[0].sdf));
    // The same shape at two sizes must not evict each other.
    let mut twin = s.objects[1].clone();
    twin.base.scale = 3.0;
    s.objects.push(twin);
    s.build(0.02, &mut c);
    assert_eq!(c.baked, 1);
    s.build(0.02, &mut c);
    assert_eq!(c.baked, 0);
    let Shape::Prism { width, .. } = &mut s.objects[0].shape else { panic!() };
    *width = 0.5;
    s.build(0.02, &mut c);
    assert_eq!(c.baked, 1);
}

#[test]
fn sub_voxel_pieces_keep_an_inside() {
    let s = Scene { objects: vec![Object::new("plate", Shape::Box { size: vec3(1.0, 0.004, 1.0) })], ..Default::default() };
    let parts = s.build(0.05, &mut BakeCache::default());
    assert!(parts[0].sdf.data.iter().any(|d| *d < 0.0));
}

#[test]
fn reference_values() {
    let r = presets::get("wing").unwrap().reference();
    assert!(r.is_wing && (r.aspect - 6.0).abs() < 1e-3 && (r.area - 3.84).abs() < 1e-3 && (r.chord - 0.8167).abs() < 1e-3);
    let r = presets::get("sphere").unwrap().reference();
    assert!(!r.is_wing && (r.area - 0.785).abs() < 0.02 && (r.chord - 1.0).abs() < 1e-3, "{r:?}");
}

#[test]
fn reference_uses_initial_pose_and_horizontal_wings() {
    let p = WingParams { both_sides: false, ..Default::default() };
    let pf = wing::planform(&p);
    let mut horizontal = Object::new("half wing", Shape::Wing(p.clone()));
    horizontal.set_key(Key { pose: Pose { pos: Vec3::X * 5.0, rot: Vec3::X * 15.0, scale: 2.0 }, ..Default::default() });
    let mut fin = Object::new("fin", Shape::Wing(p));
    fin.base.rot.x = -90.0;
    fin.base.scale = 4.0;
    let mut s = Scene { objects: vec![horizontal.clone(), fin], ..Default::default() };
    let r = s.reference();
    assert!(r.is_wing && (r.area - 4.0 * pf.area).abs() < 1e-5 && (r.chord - 2.0 * pf.mac).abs() < 1e-5, "{r:?}");
    let pivot = horizontal.pose_at(0.0).0.matrix().transform_point3(pf.quarter_mac);
    assert!(s.pivot().abs_diff_eq(pivot, 1e-6));
    let mut preferred = Object::new("whole wing", Shape::Wing(WingParams::default()));
    preferred.base.scale = 0.5;
    let mut negative = preferred.clone();
    negative.base.scale = -20.0;
    s.objects.push(negative);
    s.objects.push(preferred);
    assert!((s.reference().area - 0.96).abs() < 1e-5);
    s.objects.remove(0);
    s.objects.pop();
    s.objects.pop();
    assert!(!s.reference().is_wing);
    s.objects.push(Object::new("body", Shape::Box { size: Vec3::ONE }));
    assert!(!s.reference().is_wing);
}

#[test]
fn symmetry_requires_finite_beta_and_consistent_fin_roll() {
    assert!(!presets::get("wing").unwrap().is_symmetric(f32::NAN));
    let mut o = Object::new("fin", Shape::Wing(WingParams {
        both_sides: false, root: Profile::Naca("0012".into()), ..Default::default()
    }));
    for (t, roll) in [(0.0, -90.0), (1.0, -90.0)] {
        o.set_key(Key { t, pose: Pose { rot: Vec3::X * roll, ..Default::default() }, ..Default::default() });
    }
    let mut s = Scene { objects: vec![o], ..Default::default() };
    assert!(s.is_symmetric(0.0));
    s.objects[0].keys[1].pose.rot.x = 90.0;
    assert!(!s.is_symmetric(0.0));
}

fn check_containment(s: &Scene, p: DomainParams, end: f32, margin: f32) {
    let d = s.auto_domain(&p);
    let (lo, hi) = d.bounds();
    assert!(d.cells() <= p.budget_cells && d.n.iter().all(|&n| n % 4 == 0 && n <= 1024));
    let pieces: Vec<_> = s.objects.iter().flat_map(Object::build_meshes).collect();
    let pivot = s.pivot();
    for k in 0..=64 {
        let t = end * k as f32 / 64.0;
        for j in 0..=30 {
            let alpha = p.alpha.0 + (p.alpha.1 - p.alpha.0) * j as f32 / 30.0;
            for (m, piece) in s.transforms(t, alpha, p.beta, pivot).iter().zip(&pieces) {
                for &v in &piece.mesh.pos {
                    let w = m.transform_point3(v);
                    let w = if p.symmetric { vec3(w.x, w.y, w.z.abs()) } else { w };
                    let lower = lo + vec3(margin, margin, if p.symmetric { 0.0 } else { margin });
                    assert!(w.cmpge(lower).all() && w.cmple(hi - margin).all(),
                        "{} {} t={t} alpha={alpha}: {w} outside {lower}..{}", s.name, piece.name, hi - margin);
                }
            }
        }
    }
}

#[test]
fn auto_domain_contains_presets_and_long_wing_with_margin() {
    let mut cases: Vec<_> = presets::NAMES.iter().map(|name| presets::get(name).unwrap()).collect();
    cases.push(Scene {
        name: "long thin wing".into(),
        objects: vec![Object::new("wing", Shape::Wing(WingParams { span: 20.0, chord: 0.2, sweep_deg: 0.0, ..Default::default() }))],
        ..Default::default()
    });
    for s in cases {
        let p = DomainParams { alpha: (-10.0, 20.0), budget_cells: 12_000_000, ground: s.ground, ..Default::default() };
        check_containment(&s, p, s.loop_len, 0.01);
        if s.is_symmetric(p.beta) {
            check_containment(&s, DomainParams { symmetric: true, ..p }, s.loop_len, 0.01);
        }
    }
}

#[test]
fn auto_domain_accounts_for_keys_without_a_loop() {
    let mut o = Object::new("plate", Shape::Box { size: vec3(1.0, 0.02, 4.0) });
    for (t, roll) in [(0.0, 0.0), (1.0, 180.0)] {
        o.set_key(Key { t, pose: Pose { rot: Vec3::X * roll, ..Default::default() }, ..Default::default() });
    }
    let s = Scene { objects: vec![o], ..Default::default() };
    let p = DomainParams { alpha: (0.0, 0.0), ground: true, clearance: Some(0.01), ..Default::default() };
    check_containment(&s, p, 1.0, 0.0);
}

#[test]
fn auto_domain_accounts_for_spin_after_deflection() {
    let mut o = Object::new("spinning flap", Shape::Wing(WingParams {
        both_sides: false, span: 0.4, chord: 1.0, sweep_deg: 0.0,
        controls: vec![Control::new("flap", 0.4, 0.0, 0.95, false)], ..Default::default()
    }));
    o.spin = 1.0;
    o.ctl = vec![90.0];
    let s = Scene { objects: vec![o], loop_len: 1.0, ..Default::default() };
    let p = DomainParams { alpha: (0.0, 0.0), ground: true, clearance: Some(0.01), ..Default::default() };
    let radius = s.transforms(0.0, 0.0, 0.0, s.pivot()).iter().zip(s.objects[0].build_meshes())
        .flat_map(|(m, piece)| piece.mesh.pos.into_iter().map(move |v| m.transform_point3(v)))
        .map(|v| v.y.hypot(v.z)).fold(0.0, f32::max);
    let floor = s.auto_domain(&p).bounds().0.y;
    assert!((floor + radius + 0.01).abs() < 1e-4, "floor {floor}, radius {radius}");
    check_containment(&s, p, 1.0, 0.0);
}

#[test]
fn auto_domain_sizes() {
    for name in ["wing", "sphere", "car", "airliner"] {
        let s = presets::get(name).unwrap();
        for budget in [1, 3, 6, 12] {
            let p = DomainParams {
                budget_cells: budget * 1_000_000,
                symmetric: s.is_symmetric(0.0),
                ground: s.ground,
                ..Default::default()
            };
            let d = s.auto_domain(&p);
            let (lo, hi) = d.bounds();
            println!(
                "{name:9} {budget:2}M n={:?} cells={:.2}M dx={:.4} chord={:.1} box {:.2}..{:.2}",
                d.n,
                d.cells() as f64 / 1e6,
                d.dx,
                d.ref_len / d.dx,
                lo,
                hi
            );
            assert!(d.cells() <= p.budget_cells && d.cells() > p.budget_cells * 8 / 10);
            assert!(d.n.iter().all(|n| n % 4 == 0 && *n <= 1024));
            if d.symmetric {
                assert!((d.origin.z - 0.5 * d.dx).abs() < 1e-6);
            }
            if name == "wing" && budget == 6 {
                let c = 1.0 / d.dx;
                assert!((40.0..52.0).contains(&c), "root chord in cells: {c}");
            }
        }
    }
}

#[test]
fn imports_the_2d_scenes() {
    for name in ["car", "flap", "flap2", "neko", "planewing"] {
        let s = afoil::load(&data(&format!("{name}.afoil"))).unwrap_or_else(|e| panic!("{name}: {e}"));
        let parts = s.build(0.02, &mut BakeCache::default());
        assert!(!parts.is_empty() && parts.iter().all(|p| p.mesh.volume() > 0.0), "{name}");
        for p in &parts {
            assert!(p.mesh.open_edge_fraction() < 0.02, "{name} {}: {}", p.name, p.mesh.open_edge_fraction());
        }
    }
    let s = afoil::load(&data("flap.afoil")).unwrap();
    assert_eq!(s.loop_len, 4.0);
    // At t = 2 the flap is turned 30 degrees trailing edge down about its pivot.
    let flap = &s.objects[1];
    let (p, _) = flap.pose_at(2.0);
    let te = p.matrix().transform_point3(vec3(40.0 / 144.0, 0.0, 0.0));
    assert!(te.y < p.pos.y - 0.1, "{te}");
    assert!(afoil::import("(scene (object \"a\"", Path::new(".")).is_err());
    assert!(afoil::import("(scene)", Path::new(".")).is_err());
}

#[test]
fn static_naca_preserves_handles_and_pivot() {
    let handles = " (point 18 0)".repeat(Profile::Naca("2412".into()).nodes().len());
    let src = format!(r#"(scene (object "wing" (naca "2412" 130 90 100) (handles {handles})))"#);
    let s = afoil::import(&src, Path::new(".")).unwrap();
    let Shape::Prism { profile: Profile::Custom(nodes), .. } = &s.objects[0].shape else { panic!("handles were discarded") };
    assert!(nodes.iter().all(|n| n.h.x == 0.125 && n.h.y == 0.0));

    let src = r#"(scene (object "wing" (naca "2412" 130 90 100) (pivot 90 136))
        (object "plain" (naca "2412" 130 90 100)))"#;
    let s = afoil::import(src, Path::new(".")).unwrap();
    assert!((s.objects[0].base.pos.y - s.objects[1].base.pos.y - 0.25).abs() < 1e-6);
    assert!(matches!(s.objects[1].shape, Shape::Prism { profile: Profile::Naca(_), .. }));
    let curved = afoil::import(r#"(scene (object "curved" (naca "2412" 130 90 100) (curved)))"#, Path::new(".")).unwrap();
    assert!(matches!(curved.objects[0].shape, Shape::Prism { profile: Profile::Custom(_), .. }));
}

#[test]
fn imports_svg() {
    let car = std::fs::read(data("car.svg")).unwrap();
    assert_eq!(svg::outlines(&car).unwrap().len(), 3);
    assert_eq!(svg::import(&car, "car").unwrap().len(), 3);
    let plane = std::fs::read(data("open_airplane_profile.svg")).unwrap();
    assert!(!svg::outlines(&plane).unwrap().is_empty());
    assert!(svg::outlines(b"<svg xmlns='http://www.w3.org/2000/svg'/>").is_err());
}

#[test]
fn models_embed_and_load() {
    let m = mesh::ellipsoid(vec3(2.0, 1.0, 1.0));
    let e = EmbeddedMesh::from_mesh(&m);
    let back = e.to_mesh();
    assert!(back.open_edge_fraction() < 1e-6 && (back.volume() - m.volume()).abs() < 1e-3);
    let path = std::env::temp_dir().join(format!("k3d-geom-test-{}.stl", std::process::id()));
    let mut stl = String::from("solid s\n");
    for t in &m.tri {
        stl += "facet normal 0 0 0\nouter loop\n";
        for v in m.corners(t) {
            stl += &format!("vertex {} {} {}\n", v.x, v.y, v.z);
        }
        stl += "endloop\nendfacet\n";
    }
    std::fs::write(&path, stl).unwrap();
    let shape = Shape::import_model(&path);
    std::fs::remove_file(&path).unwrap();
    let shape = shape.unwrap();
    assert!(matches!(shape, Shape::Model { shell: false, up_z: true, .. }));
    let s = Scene { objects: vec![Object::new("m", shape)], ..Default::default() };
    let parts = s.build(0.03, &mut BakeCache::default());
    let (lo, hi) = parts[0].mesh.bounds();
    assert!(((hi - lo).x - 1.5).abs() < 1e-3);
}

/// A binary glTF file from its two chunks.
fn glb(json: &str, bin: &[u8]) -> Vec<u8> {
    let mut json = json.as_bytes().to_vec();
    json.resize(json.len().next_multiple_of(4), b' ');
    let mut glb = b"glTF".to_vec();
    glb.extend(2u32.to_le_bytes());
    glb.extend(((28 + json.len() + bin.len()) as u32).to_le_bytes());
    for (tag, bytes) in [(b"JSON", json.as_slice()), (b"BIN\0", bin)] {
        glb.extend((bytes.len() as u32).to_le_bytes());
        glb.extend(tag);
        glb.extend(bytes);
    }
    glb
}

/// Import a file with these contents.
fn import(name: &str, bytes: &[u8]) -> Object {
    let path = std::env::temp_dir().join(format!("k3d-geom-{}-{name}", std::process::id()));
    std::fs::write(&path, bytes).unwrap();
    let object = Object::import_model("m", &path);
    std::fs::remove_file(&path).unwrap();
    object.unwrap()
}

fn embedded(o: &Object) -> &EmbeddedMesh {
    let Shape::Model { mesh, .. } = &o.shape else { panic!("{:?}", o.shape) };
    mesh
}

fn near(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 0.01)
}

#[test]
fn materials_survive_from_glb_to_scene_file_and_back() {
    // The faces of a cube in four pieces: paint, glass, rubber, and paint again.
    let cube = mesh::cuboid(Vec3::ONE);
    let mut bin: Vec<u8> = cube.pos.iter().flat_map(|v| v.to_array()).flat_map(f32::to_le_bytes).collect();
    bin.extend(cube.tri.iter().flatten().flat_map(|i| (*i as u16).to_le_bytes()));
    let piece = |k: usize, m: usize| format!(r#"{{"attributes":{{"POSITION":0}},"indices":{},"material":{m}}}"#, k + 1);
    let part = |at: usize| format!(r#"{{"bufferView":1,"byteOffset":{},"componentType":5123,"count":9,"type":"SCALAR"}}"#, at * 18);
    let file = |materials: &str| {
        let json = format!(
            r#"{{"asset":{{"version":"2.0"}},"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0}}],
            "materials":{materials},"meshes":[{{"primitives":[{},{},{},{}]}}],"buffers":[{{"byteLength":168}}],
            "bufferViews":[{{"buffer":0,"byteLength":96}},{{"buffer":0,"byteOffset":96,"byteLength":72}}],
            "accessors":[{{"bufferView":0,"componentType":5126,"count":8,"type":"VEC3","min":[-0.5,-0.5,-0.5],"max":[0.5,0.5,0.5]}},
            {},{},{},{}]}}"#,
            piece(0, 0), piece(1, 1), piece(2, 2), piece(3, 0), part(0), part(1), part(2), part(3)
        );
        glb(&json, &bin)
    };
    let o = import(
        "colours.glb",
        &file(r#"[{"pbrMetallicRoughness":{"baseColorFactor":[1,0,0,1],"metallicFactor":0.25,"roughnessFactor":0.5}},
            {"alphaMode":"BLEND","pbrMetallicRoughness":{"baseColorFactor":[1,1,1,0.1],"metallicFactor":0,"roughnessFactor":0}},
            {"pbrMetallicRoughness":{"baseColorFactor":[0.2140411,0.2140411,0.2140411,1],"metallicFactor":0,"roughnessFactor":0.75}}]"#),
    );
    assert!(o.own_colors && near(o.color, [1.0, 0.0, 0.0]), "the largest area gives the single colour: {:?}", o.color);
    let scene = Scene { objects: vec![o], ..Default::default() };
    let back = Scene::from_json(&scene.to_json()).unwrap();
    assert_eq!(back, scene);
    let m = embedded(&back.objects[0]).to_mesh();
    assert_eq!(m.mat, [0, 0, 0, 1, 1, 1, 2, 2, 2, 0, 0, 0]);
    assert_eq!(m.materials.len(), 3);
    assert_eq!((m.materials[0].rough, m.materials[0].metal), (0.5, 0.25));
    // Clear glass is dark, linear light has become sRGB.
    assert!(m.materials[1].color[0] < 0.25 && near(m.materials[2].color, [0.5; 3]), "{:?}", m.materials);

    // Through the build to the vertices of the renderer.
    let parts = back.build(0.1, &mut BakeCache::default());
    assert!(parts[0].own_colors);
    let v = parts[0].mesh.render_vertices();
    assert_eq!(v.len(), 36);
    assert_eq!(v[0][5].to_le_bytes(), [255, 0, 0, 128]);
    assert_eq!(v[20][5].to_le_bytes(), [127, 127, 127, 191]);
    for (k, v) in v.iter().enumerate() {
        // The corners of a cube stay sharp: every normal is along an axis and points outward.
        let n = [v[3] as i16, (v[3] >> 16) as i16, v[4] as i16];
        let axis = n.iter().position(|c| c.unsigned_abs() == 32767).unwrap();
        assert_eq!(n.iter().filter(|c| **c != 0).count(), 1, "{k}: {n:?}");
        assert!(f32::from_bits(v[axis]) * n[axis] as f32 > 0.0);
    }

    // Files from before there were materials: the same mesh in one colour.
    let mut old: serde_json::Value = serde_json::from_str(&scene.to_json()).unwrap();
    old.as_object_mut().unwrap().remove("surface").unwrap();
    let object = old["objects"][0].as_object_mut().unwrap();
    object.remove("own_colors").unwrap();
    let mesh = object["shape"]["Model"]["mesh"].as_object_mut().unwrap();
    assert!(mesh.remove("mat").is_some() && mesh.remove("materials").is_some());
    let old = Scene::from_json(&old.to_string()).unwrap();
    assert_eq!(old.surface, SurfaceFlow::Auto);
    let plain = embedded(&old.objects[0]).to_mesh();
    assert!(plain.tri == m.tri && plain.pos == m.pos && plain.mat.is_empty() && plain.materials.is_empty());
    // Such a file is written again without the new fields of the mesh.
    assert!(!old.to_json().contains("materials"));

    // Damage costs colours, not the model.
    let mut broken = embedded(&back.objects[0]).clone();
    for mat in ["", "/////////////w==", "AAA="] {
        broken.mat = mat.into();
        let b = broken.to_mesh();
        assert!(b.tri == m.tri && b.mat.len() == 12 && b.mat.iter().all(|i| *i < 3), "{mat}: {:?}", b.mat);
    }
}

#[test]
fn one_material_gives_the_object_its_colour() {
    let obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n";
    let o = import("plain.obj", obj.as_bytes());
    assert!(!embedded(&o).has_materials() && o.color == Material::default().color);

    let library = std::env::temp_dir().join(format!("k3d-geom-{}.mtl", std::process::id()));
    std::fs::write(&library, "newmtl a\nKd 0.2 0.4 0.6\nNs 100\nnewmtl b\nKd 0.9 0.1 0.1\n").unwrap();
    let head = format!("mtllib {}\n", library.file_name().unwrap().to_str().unwrap());
    let one = import("one.obj", (head.clone() + "usemtl a\n" + obj).as_bytes());
    let two = import("two.obj", (head + "usemtl a\n" + &obj.replace("f 2 3 4", "usemtl b\nf 2 3 4")).as_bytes());
    std::fs::remove_file(&library).unwrap();
    assert!(!embedded(&one).has_materials() && near(one.color, [0.2, 0.4, 0.6]));
    let m = embedded(&two).to_mesh();
    assert_eq!(m.mat, [0, 0, 1, 1]);
    assert!(near(m.materials[1].color, [0.9, 0.1, 0.1]) && m.materials[0].rough < m.materials[1].rough);
}

#[test]
fn only_smooth_round_bodies_at_low_reynolds_numbers_are_laminar() {
    let laminar = |name: &str, re| presets::get(name).unwrap().is_laminar(re);
    assert!(laminar("sphere", 1e5) && laminar("cylinder", 2.9e5));
    assert!(!laminar("sphere", 3e5) && !laminar("cylinder", 1e6));
    for name in ["wing", "car", "airliner", "neko", "propeller"] {
        assert!(!laminar(name, 1e4), "{name}");
    }
    // One other body that is visible is enough, and an empty tunnel has no layer.
    let mut s = presets::get("sphere").unwrap();
    s.objects.push(Object::new("box", Shape::Box { size: Vec3::ONE }));
    assert!(!s.is_laminar(1e5));
    s.objects[1].visible = false;
    assert!(s.is_laminar(1e5));
    s.objects[0].visible = false;
    assert!(!s.is_laminar(1e5));
    // A choice by hand holds for everything, and is saved.
    let mut wing = presets::get("wing").unwrap();
    wing.surface = SurfaceFlow::Laminar;
    let wing = Scene::from_json(&wing.to_json()).unwrap();
    assert!(wing.is_laminar(1e7));
    let mut s = presets::get("sphere").unwrap();
    s.surface = SurfaceFlow::Turbulent;
    assert!(!s.is_laminar(1e4));
}

#[test]
fn imports_generated_obj_and_glb_cubes() {
    let cube = mesh::cuboid(Vec3::ONE);
    let mut obj = String::new();
    for v in &cube.pos {
        obj += &format!("v {} {} {}\n", v.x, v.y, v.z);
    }
    for &[a, b, c] in &cube.tri {
        obj += &format!("f {} {} {}\n", a + 1, b + 1, c + 1);
    }

    let mut bin = vec![];
    for v in &cube.pos {
        for x in v.to_array() {
            bin.extend(x.to_le_bytes());
        }
    }
    for &i in cube.tri.iter().flatten() {
        bin.extend((i as u16).to_le_bytes());
    }
    let glb = glb(r#"{"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],
        "nodes":[{"translation":[3,4,5],"children":[1]},{"mesh":0,"scale":[2,1,1]}],
        "meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}],
        "buffers":[{"byteLength":168}],
        "bufferViews":[{"buffer":0,"byteLength":96},{"buffer":0,"byteOffset":96,"byteLength":72}],
        "accessors":[{"bufferView":0,"componentType":5126,"count":8,"type":"VEC3",
                      "min":[-0.5,-0.5,-0.5],"max":[0.5,0.5,0.5]},
                     {"bufferView":1,"componentType":5123,"count":36,"type":"SCALAR"}]}"#, &bin);
    for (ext, bytes, center, size) in [
        ("obj", obj.as_bytes(), Vec3::ZERO, Vec3::ONE),
        ("glb", glb.as_slice(), vec3(3.0, 4.0, 5.0), vec3(2.0, 1.0, 1.0)),
    ] {
        let path = std::env::temp_dir().join(format!("k3d-geom-cube-{}.{ext}", std::process::id()));
        std::fs::write(&path, bytes).unwrap();
        let shape = Shape::import_model(&path);
        std::fs::remove_file(&path).unwrap();
        let shape = shape.unwrap();
        let Shape::Model { mesh, up_z: false, shell: false, .. } = &shape else { panic!("{ext}: {shape:?}") };
        let m = mesh.to_mesh();
        assert_eq!(m.tri.len(), 12);
        assert!(m.open_edge_fraction() < 1e-6 && (m.volume() - size.x).abs() < 1e-5, "{ext}");
        let (lo, hi) = m.bounds();
        assert!(lo.abs_diff_eq(center - size * 0.5, 1e-6) && hi.abs_diff_eq(center + size * 0.5, 1e-6), "{ext}: {lo}..{hi}");
        let (lo, hi) = Object::new("cube", shape).build_meshes()[0].mesh.bounds();
        assert!((hi - lo).abs_diff_eq(size * (1.5 / size.x), 1e-6));
    }
}

#[test]
fn non_finite_shape_inputs_and_overflowing_model_bounds() {
    for shape in [
        Shape::Prism { profile: Profile::default(), chord: 1.0, width: 1.0, round: f32::NAN },
        Shape::Fuselage { length: 1.0, diameter: 1.0, nose: f32::NAN, tail: f32::NAN },
        Shape::Rotor(RotorParams { pitch: f32::NAN, chord: f32::INFINITY, taper: f32::NAN, ..Default::default() }),
    ] {
        let pieces = Object::new("shape", shape).build_meshes();
        assert!(!pieces[0].mesh.tri.is_empty());
        assert!(pieces[0].mesh.pos.iter().all(|p| p.is_finite()));
    }
    let mut model = EmbeddedMesh::from_mesh(&mesh::cuboid(Vec3::ONE));
    model.lo.x = -2e38;
    model.hi.x = 2e38;
    let shape = Shape::Model { path: "cube".into(), mesh: model.into(), size: 1.0, up_z: false, shell: false };
    let s = Scene { objects: vec![Object::new("model", shape)], ..Default::default() };
    let s = Scene::from_json(&s.to_json()).unwrap();
    let Shape::Model { mesh, .. } = &s.objects[0].shape else { panic!() };
    assert!(mesh.to_mesh().tri.is_empty());
    let pieces = s.objects[0].build_meshes();
    assert!(pieces[0].mesh.pos.iter().all(|p| p.is_finite()));
}

#[test]
fn part_limit() {
    let p = WingParams {
        controls: (0..8).map(|i| Control::new("c", 0.7, i as f32 * 0.12, i as f32 * 0.12 + 0.1, false)).collect(),
        ..Default::default()
    };
    let s = Scene { objects: (0..3).map(|_| Object::new("w", Shape::Wing(p.clone()))).collect(), ..Default::default() };
    let n = s.build(0.1, &mut BakeCache::default()).len();
    assert!(n == 32 && s.transforms(0.0, 0.0, 0.0, Vec3::ZERO).len() == 32);
}

/// K3D_DUMP=<dir> writes every preset's triangles for a visual check.
#[test]
fn dump_presets() {
    let Ok(dir) = std::env::var("K3D_DUMP") else { return };
    for name in presets::NAMES {
        let s = presets::get(name).unwrap();
        let parts = s.build(0.08, &mut BakeCache::default());
        let mut s2 = s.clone();
        s2.objects.iter_mut().for_each(|o| o.ctl.iter_mut().for_each(|c| *c = 0.0));
        let mut defl = s.clone();
        defl.objects.iter_mut().for_each(|o| o.ctl.iter_mut().for_each(|c| *c = 30.0));
        for (tag, scene, t) in [("", &s2, 0.0), ("_defl", &defl, 2.5)] {
            let w = scene.transforms(t, 0.0, 0.0, Vec3::ZERO);
            let mut out = String::new();
            for (i, p) in parts.iter().enumerate() {
                for tri in &p.mesh.tri {
                    for v in p.mesh.corners(tri) {
                        let v = w[i].transform_point3(v);
                        out += &format!("{} {} {} ", v.x, v.y, v.z);
                    }
                    out += &format!("{} {} {}\n", p.color[0], p.color[1], p.color[2]);
                }
            }
            std::fs::write(format!("{dir}/{name}{tag}.txt"), out).unwrap();
        }
    }
}

/// cargo test --release -p k3d-geom build_times -- --nocapture --test-threads=1
#[test]
fn build_times() {
    for name in presets::NAMES {
        let s = presets::get(name).unwrap();
        let p = DomainParams { symmetric: s.is_symmetric(0.0), ground: s.ground, ..Default::default() };
        let t = std::time::Instant::now();
        let d = s.auto_domain(&p);
        let td = t.elapsed();
        let t = std::time::Instant::now();
        let parts = s.build(d.dx, &mut BakeCache::default());
        let thin = parts.iter().filter(|p| p.sdf.data.iter().all(|v| *v >= 0.0)).count();
        let voxels: usize = parts.iter().map(|p| p.sdf.data.len()).sum();
        println!(
            "{name:9} parts={:2} dx={:.4} domain {td:?} build {:?} voxels={:.1}M no-interior={thin}",
            parts.len(),
            d.dx,
            t.elapsed(),
            voxels as f64 / 1e6
        );
    }
}

#[test]
fn wing_scene_timings() {
    use std::{hint::black_box, time::Instant};
    let s = presets::get("wing").unwrap();
    let pivot = s.pivot();
    let p = DomainParams { alpha: (-10.0, 20.0), ..Default::default() };
    black_box(s.transforms(0.0, 0.0, 0.0, pivot));
    black_box(s.auto_domain(&p));
    let start = Instant::now();
    for _ in 0..10_000 {
        black_box(black_box(&s).transforms(0.0, 10.0, 0.0, pivot));
    }
    let transforms = start.elapsed() / 10_000;
    let start = Instant::now();
    for _ in 0..100 {
        black_box(black_box(&s).auto_domain(&p));
    }
    println!("wing transforms {transforms:?}, auto_domain {:?}", start.elapsed() / 100);
}

#[test]
fn a_rotor_gives_the_scene_its_size_and_is_no_wall() {
    let s = presets::get("propeller").unwrap();
    let r = s.reference();
    assert!(s.is_led_by_rotor() && !r.is_wing && r.chord == 2.0 && (r.area - std::f32::consts::PI).abs() < 1e-5);
    let parts = s.build(0.04, &mut BakeCache::default());
    assert!(parts.len() == 1 && parts[0].sdf.data.iter().all(|d| *d > 0.0) && !parts[0].mesh.tri.is_empty());
    // Two blades span a line, but the box has room for the disc.
    let d = s.auto_domain(&DomainParams::default());
    let (lo, hi) = d.bounds();
    assert!(lo.z < -1.5 && hi.z > 1.5 && d.ref_len == 2.0, "{lo} {hi}");
    let (lo, hi) = s.bounds().unwrap();
    assert!((hi - lo).z > 1.99 && (hi - lo).y > 1.99);
    // A wing leads where there is one; a helicopter counts the area of its bodies.
    assert!(!presets::get("propeller_wing").unwrap().is_led_by_rotor());
    let h = presets::get("helicopter").unwrap();
    let r = h.reference();
    assert!(h.is_led_by_rotor() && (r.chord - 7.7).abs() < 1e-5 && (0.8..4.0).contains(&r.area), "{r:?}");
    let (lo, hi) = h.auto_domain(&DomainParams::default()).bounds();
    assert!(-lo.y > 1.2 * hi.y, "room for the wake below: {lo} {hi}");
}

#[test]
fn the_windmill_has_walls_that_turn() {
    let s = presets::get("windmill").unwrap();
    assert!(s.objects[0].shape.is_solid() && s.main_rotor().is_none() && !s.is_led_by_rotor() && !s.is_symmetric(0.0));
    assert!(s.objects[0].spin != 0.0 && s.loop_len > 0.0);
    // It turns about its axis, and a turned blade stays in the box.
    let (a, b) = (s.transforms(0.0, 0.0, 0.0, s.pivot()), s.transforms(0.25, 0.0, 0.0, s.pivot()));
    assert!(a[0] != b[0] && (b[0].transform_point3(Vec3::X) - Vec3::X).length() < 1e-5);
    let mesh = &s.objects[0].build_meshes()[0].mesh;
    let (lo, hi) = mesh.bounds();
    assert!(mesh.volume() > 0.0 && hi.y > 0.99 && lo.y < -0.4);
    assert_eq!(Scene::from_json(&s.to_json()).unwrap(), s);
}

#[test]
fn a_scene_with_the_old_propeller_opens() {
    let old = r#"{"version":1,"name":"propeller","objects":[{"name":"propeller","shape":{"Propeller":{"diameter":2.0,"blades":3,"chord":0.22,"pitch_deg":22.0,"hub":0.32}},"color":[0.7,0.7,0.7],"visible":true,"base":{"pos":[0.0,0.0,0.0],"rot":[0.0,0.0,0.0],"scale":1.0},"keys":[],"ctl":[],"spin":0.5}],"loop_len":2.0,"ground":false}"#;
    let s = Scene::from_json(old).unwrap();
    let Shape::Rotor(p) = &s.objects[0].shape else { panic!() };
    assert!(p.is_unset() && p.blades == 3 && (p.pitch / p.diameter - 0.95).abs() < 0.01, "{p:?}");
    assert_eq!(Scene::from_json(&s.to_json()).unwrap(), s);
    // Rotation and weight change no geometry, the chord does.
    let key = |f: &dyn Fn(&mut RotorParams)| {
        let mut o = s.objects[0].clone();
        let Shape::Rotor(p) = &mut o.shape else { panic!() };
        f(p);
        o.geometry_key()
    };
    assert!(key(&|p| p.rpm = 900.0) == key(&|p| p.mass = 7.0) && key(&|p| p.chord *= 1.1) != key(&|_| ()));
}
