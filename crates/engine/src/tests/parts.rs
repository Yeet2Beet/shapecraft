//! Printed-part helpers: Hole, the part library, Split with Connectors, Mesh to Solid and Motion Check.

use std::f64::consts::PI;

use glam::DVec3;
use serde_json::{Value, json};
use shapecraft_kernel::{Axis, BoolOp, Shape};

use super::session;
use crate::Session;

fn info(s: &mut Session, id: u64) -> Value {
    s.execute("inspect", &json!({"body": id, "faces": false})).unwrap().value["bodies"][0].clone()
}

fn vol(s: &mut Session, id: u64) -> f64 {
    info(s, id)["volume_mm3"].as_f64().unwrap()
}

fn shape(s: &Session, id: u64) -> Shape {
    s.doc.body(shapecraft_doc::ItemId(id)).unwrap().shape.clone()
}

fn overlap(s: &Session, a: &Shape, b: &Shape) -> f64 {
    s.kernel.boolean(BoolOp::Intersect, a, b).map_or(0.0, |c| s.kernel.mass_props(&c).map_or(0.0, |m| m.volume))
}

/// The face of body `id` facing `dir` whose centre is highest along it.
fn face_toward(s: &mut Session, id: u64, dir: [f64; 3]) -> u64 {
    let v = s.execute("inspect", &json!({"body": id})).unwrap().value;
    let d = DVec3::from(dir);
    v["bodies"][0]["faces"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|f| {
            f["planar"] == json!(true)
                && DVec3::new(f["normal"][0].as_f64().unwrap(), f["normal"][1].as_f64().unwrap(), f["normal"][2].as_f64().unwrap()).dot(d)
                    > 0.999
        })
        .max_by(|a, b| {
            let c = |f: &Value| {
                DVec3::new(f["center"][0].as_f64().unwrap(), f["center"][1].as_f64().unwrap(), f["center"][2].as_f64().unwrap()).dot(d)
            };
            c(a).total_cmp(&c(b))
        })
        .unwrap()["face"]
        .as_u64()
        .unwrap()
}

/// A 40 × 30 × 10 block on the XY plane, centred on the origin.
fn block(s: &mut Session) -> u64 {
    s.execute("primitive", &json!({"kind": "box", "length": 40, "width": 30, "height": 10})).unwrap().value["body"].as_u64().unwrap()
}

#[test]
fn holes_take_out_what_their_screw_needs() {
    let mut s = session();
    let b = block(&mut s);
    let mut v = vol(&mut s, b);
    let top = face_toward(&mut s, b, [0.0, 0.0, 1.0]);
    // M3 clearance: 3.4 mm, through.
    s.execute("hole", &json!({"body": b, "face": top, "size": "M3"})).unwrap();
    let now = vol(&mut s, b);
    assert!((v - now - PI * 1.7f64.powi(2) * 10.0).abs() < 1e-6, "{}", v - now);
    v = now;
    // Counterbore for a socket head: 6.5 mm, 3.4 deep, then the 3.4 mm hole.
    let top = face_toward(&mut s, b, [0.0, 0.0, 1.0]);
    s.execute("hole", &json!({"body": b, "face": top, "at": [12, 0, 10], "size": "M3", "kind": "counterbore"})).unwrap();
    let now = vol(&mut s, b);
    assert!((v - now - PI * (3.25f64.powi(2) * 3.4 + 1.7f64.powi(2) * 6.6)).abs() < 1e-6);
    v = now;
    // 90° countersink from 6.9 mm down to the hole.
    let top = face_toward(&mut s, b, [0.0, 0.0, 1.0]);
    s.execute("hole", &json!({"body": b, "face": top, "at": [-12, 0, 10], "size": "M3", "kind": "countersink"})).unwrap();
    let now = vol(&mut s, b);
    let (r0, r1) = (3.45, 1.7);
    let cone = PI * (r0 - r1) / 3.0 * (r0 * r0 + r0 * r1 + r1 * r1);
    assert!((v - now - (cone + PI * r1 * r1 * (10.0 - (r0 - r1)))).abs() < 1e-6);
    v = now;
    // Two heat-set inserts: 4.0 mm, 6.7 deep (blind).
    let top = face_toward(&mut s, b, [0.0, 0.0, 1.0]);
    let r = s.execute("hole", &json!({"body": b, "face": top, "points": [[0, 10, 10], [0, -10, 10]], "fit": "insert"})).unwrap().value;
    assert_eq!(r["depth"], json!(6.7));
    let now = vol(&mut s, b);
    assert!((v - now - 2.0 * PI * 4.0 * 6.7).abs() < 1e-6);
    // Unknown sizes and fits say what there is.
    let e = s.execute("hole", &json!({"body": b, "face": top, "size": "M7"})).unwrap_err().to_string();
    assert!(e.contains("M2.5") && e.contains("M10"), "{e}");
    assert!(s.execute("hole", &json!({"body": b, "face": top, "fit": "insert", "kind": "counterbore"})).is_err());
    // Nothing picked: asks for a face.
    s.selection.clear();
    let e = s.execute("hole", &json!({})).unwrap_err().to_string();
    assert!(e.contains("select a flat face"), "{e}");
}

/// A hole is a history step: changing its size rebuilds the part with the new one.
#[test]
fn a_holes_size_can_be_changed_later() {
    let mut s = session();
    let b = block(&mut s);
    let top = face_toward(&mut s, b, [0.0, 0.0, 1.0]);
    s.execute("hole", &json!({"body": b, "face": top, "size": "M3"})).unwrap();
    let step = s.doc.history.len() - 1;
    s.execute("edit_step", &json!({"step": step, "params": {"size": "M5"}, "strict": true})).unwrap();
    let b = s.doc.bodies[0].id.0;
    assert!((40.0 * 30.0 * 10.0 - vol(&mut s, b) - PI * 2.75f64.powi(2) * 10.0).abs() < 1e-6);
}

#[test]
fn the_box_lid_fits_with_its_clearance() {
    let mut s = session();
    let r = s
        .execute(
            "part",
            &json!({"kind": "box_with_lid", "length": 60, "width": 40, "height": 30, "wall": 2, "radius": 3, "clearance": 0.2}),
        )
        .unwrap()
        .value;
    let (bx, lid) = (r["body"].as_u64().unwrap(), r["lid"].as_u64().unwrap());
    let (bs, ls) = (shape(&s, bx), shape(&s, lid));
    assert!(vol(&mut s, bx) > 0.0 && vol(&mut s, lid) > 0.0);
    // Turned over and set on the box: the plate rests on the rim and the lip goes in without touching.
    let flipped = s.kernel.rotate(&ls, Axis::new(DVec3::new(70.0, 0.0, 0.0), DVec3::X), PI).unwrap();
    let seated = s.kernel.translate(&flipped, DVec3::new(-70.0, 0.0, 32.0)).unwrap();
    assert!(overlap(&s, &bs, &seated) < 1e-6, "the lid runs into the box");
    let bb = s.kernel.bounds(&seated).unwrap();
    assert!((bb.min.z - 26.0).abs() < 1e-6 && (bb.max.z - 32.0).abs() < 1e-6, "{bb:?}");
    // The lip sits 0.2 mm off the walls: 0.3 mm sideways, it hits.
    let shoved = s.kernel.translate(&seated, DVec3::new(0.3, 0.0, 0.0)).unwrap();
    assert!(overlap(&s, &bs, &shoved) > 1e-3);
}

#[test]
fn standoff_snap_hook_and_hinge() {
    let mut s = session();
    // A standoff for an M3 insert: 7.2 mm round, 8 tall, a 4.0 mm hole 6.7 deep.
    let r = s.execute("part", &json!({"kind": "standoff", "fit": "insert"})).unwrap().value;
    let so = r["body"].as_u64().unwrap();
    assert!((vol(&mut s, so) - (PI * 3.6f64.powi(2) * 8.0 - PI * 2.0f64.powi(2) * 6.7)).abs() < 1e-6);
    // Joined to a plate, it makes one body.
    let plate =
        s.execute("primitive", &json!({"kind": "box", "length": 30, "width": 30, "height": 2, "at": [50, 0, -2]})).unwrap().value["body"]
            .as_u64()
            .unwrap();
    s.execute("part", &json!({"kind": "standoff", "at": [50, 0, 0], "body": plate})).unwrap();
    assert!(vol(&mut s, plate) > 30.0 * 30.0 * 2.0 + 100.0);
    // A snap hook: its side outline pulled 6 mm.
    let r = s.execute("part", &json!({"kind": "snap_hook", "at": [0, 50, 0]})).unwrap().value;
    let hook = r["body"].as_u64().unwrap();
    let area = 1.6 * 15.0 + 0.5 * 1.0 * 3.0;
    assert!((vol(&mut s, hook) - area * 6.0).abs() < 1e-6, "{}", vol(&mut s, hook));
    // A print-in-place hinge: two bodies that never touch, turning through 180° about the pin without running into
    // each other, and held on the pin (pulled straight off, B hits it).
    let r = s.execute("part", &json!({"kind": "hinge", "at": [0, 100, 0]})).unwrap().value;
    let (a, b) = (r["bodies"][0].as_u64().unwrap(), r["bodies"][1].as_u64().unwrap());
    assert!(overlap(&s, &shape(&s, a), &shape(&s, b)) < 1e-6);
    let m = s
        .execute(
            "motion_check",
            &json!({"body": b, "origin": [0, 100, 3], "axis": [1, 0, 0], "from": 0, "to": 180, "steps": 18, "against": [a]}),
        )
        .unwrap()
        .value;
    assert_eq!(m["clear"], json!(true), "{m}");
    let m = s.execute("motion_check", &json!({"body": b, "by": [0, 0, 3], "from": 0, "to": 1, "steps": 4, "against": [a]})).unwrap().value;
    assert_eq!(m["clear"], json!(false), "{m}");
}

#[test]
fn split_with_pins_and_dowels() {
    let mut s = session();
    let b =
        s.execute("primitive", &json!({"kind": "box", "length": 80, "width": 30, "height": 20})).unwrap().value["body"].as_u64().unwrap();
    let r = s
        .execute(
            "split_connect",
            &json!({"body": b, "origin": [0, 0, 0], "normal": [1, 0, 0], "count": 2, "diameter": 5, "length": 10, "clearance": 0.2}),
        )
        .unwrap()
        .value;
    let (lo, up) = (r["bodies"][0].as_u64().unwrap(), r["bodies"][1].as_u64().unwrap());
    assert_eq!(r["points"].as_array().unwrap().len(), 2);
    // Each pin adds 2.5² π · 5 (and the hair it sinks in), each hole takes 2.7² π · 5.2.
    let total = vol(&mut s, lo) + vol(&mut s, up);
    let want = 80.0 * 30.0 * 20.0 + 2.0 * (PI * 2.5f64.powi(2) * 5.0 - PI * 2.7f64.powi(2) * 5.2);
    assert!((total - want).abs() < 1e-3, "{total} vs {want}");
    // Put together, the pins sit in their holes without touching.
    assert!(overlap(&s, &shape(&s, lo), &shape(&s, up)) < 1e-6);
    // Dowels: holes in both pieces and a loose dowel for each.
    let mut s = session();
    let b =
        s.execute("primitive", &json!({"kind": "box", "length": 80, "width": 30, "height": 20})).unwrap().value["body"].as_u64().unwrap();
    let r = s
        .execute("split_connect", &json!({"body": b, "origin": [0, 0, 0], "normal": [1, 0, 0], "kind": "dowel", "count": 3}))
        .unwrap()
        .value;
    assert_eq!(r["dowels"].as_array().unwrap().len(), 3);
    assert_eq!(s.doc.bodies.len(), 5);
    // A cut that misses the body says so.
    assert!(s.execute("split_connect", &json!({"body": b, "origin": [500, 0, 0], "normal": [1, 0, 0]})).is_err());
}

/// An STL's triangles become an exact body whose flat sides are single faces, and Fillet, Shell and Hole work on it.
#[test]
fn mesh_to_solid_makes_an_editable_body() {
    let mut s = session();
    s.execute("primitive", &json!({"kind": "box", "length": 30, "width": 30, "height": 10})).unwrap();
    let d = std::env::temp_dir().join(format!("shapecraft-parts-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    let stl = d.join("box.stl").to_string_lossy().into_owned();
    s.execute("export_stl", &json!({"path": stl})).unwrap();
    let mut s = session();
    let m = s.execute("import_file", &json!({"path": stl})).unwrap().value["bodies"][0].as_u64().unwrap();
    assert!(s.execute("fillet", &json!({"body": m, "edges": [0], "radius": 1})).is_err(), "a mesh takes no fillet");
    let r = s.execute("mesh_to_solid", &json!({"body": m})).unwrap().value;
    assert_eq!(r["faces"], json!(6));
    assert!((vol(&mut s, m) - 9000.0).abs() < 1e-3);
    assert!(!s.doc.body(shapecraft_doc::ItemId(m)).unwrap().is_mesh());
    s.execute("select", &json!({"picks": [{"kind": "body", "body": m}]})).unwrap();
    s.execute("fillet", &json!({"radius": 1})).unwrap();
    let top = face_toward(&mut s, m, [0.0, 0.0, 1.0]);
    s.execute("hole", &json!({"body": m, "face": top, "size": "M4"})).unwrap();
    let _ = std::fs::remove_dir_all(&d);
    // An exact body is refused.
    assert!(s.execute("mesh_to_solid", &json!({"body": m})).is_err());
}

#[test]
fn motion_check_finds_where_a_lid_hits() {
    let mut s = session();
    s.execute("primitive", &json!({"kind": "box", "length": 40, "width": 40, "height": 20})).unwrap();
    let lid =
        s.execute("primitive", &json!({"kind": "box", "length": 40, "width": 40, "height": 2, "at": [0, 0, 20]})).unwrap().value["body"]
            .as_u64()
            .unwrap();
    // Hinged at the back edge: opening (back over the hinge) is clear, closing further runs into the box at once.
    let open = s
        .execute("motion_check", &json!({"body": lid, "origin": [0, 20, 20], "axis": [1, 0, 0], "from": 0, "to": -120, "steps": 12}))
        .unwrap()
        .value;
    assert_eq!(open["clear"], json!(true), "{open}");
    let shut = s
        .execute("motion_check", &json!({"body": lid, "origin": [0, 20, 20], "axis": [1, 0, 0], "from": 0, "to": 30, "steps": 3}))
        .unwrap()
        .value;
    assert_eq!(shut["first_collision"], json!(10.0), "{shut}");
    // It only looks: nothing moved, nothing went into the history.
    assert_eq!(info(&mut s, lid)["bounds"]["min"][2], json!(20.0));
}

/// What the review found: a hole's body without its face, a mesh of two parts, connectors outside the body.
#[test]
fn printed_part_tools_refuse_what_they_cant_do_right() {
    let mut s = session();
    let a = block(&mut s);
    let b =
        s.execute("primitive", &json!({"kind": "box", "length": 10, "width": 10, "height": 10, "at": [100, 0, 0]})).unwrap().value["body"]
            .as_u64()
            .unwrap();
    // A face of body a picked, the hole asked for on body b: refused, not cut into a.
    let top = face_toward(&mut s, a, [0.0, 0.0, 1.0]);
    s.execute("select", &json!({"picks": [{"kind": "face", "body": a, "face": top}]})).unwrap();
    let before = vol(&mut s, a);
    let e = s.execute("hole", &json!({"body": b})).unwrap_err().to_string();
    assert!(e.contains("which face"), "{e}");
    assert_eq!(vol(&mut s, a), before);
    // Connectors placed outside the cut face are refused.
    let e = s
        .execute("split_connect", &json!({"body": a, "origin": [0, 0, 0], "normal": [1, 0, 0], "points": [[0, 100, 5]]}))
        .unwrap_err()
        .to_string();
    assert!(e.contains("doesn't fit inside"), "{e}");
    // One mesh body of two separate cubes: the solid would hold only one, so it's refused and the mesh stays.
    let cube = |at: f64| -> Vec<DVec3> {
        (0..8).map(|i| DVec3::new(at + 10.0 * (i & 1) as f64, 10.0 * ((i >> 1) & 1) as f64, 10.0 * ((i >> 2) & 1) as f64)).collect()
    };
    let quads = [[0u32, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let mut pts = cube(0.0);
    pts.extend(cube(50.0));
    let mut idx = Vec::new();
    for off in [0u32, 8] {
        for q in quads {
            idx.extend([q[0], q[1], q[2], q[0], q[2], q[3]].map(|i| i + off));
        }
    }
    let facets = shapecraft_doc::Facets::new(pts, &idx).unwrap();
    assert!(facets.is_closed());
    let mut s = session();
    let m = crate::cmd::model::add_mesh_body(&mut s, facets, "Two".into()).unwrap().0;
    match s.execute("mesh_to_solid", &json!({"body": m})) {
        // Either both cubes come along (2000 mm³), or it's refused and the mesh stays.
        Ok(_) => assert!((vol(&mut s, m) - 2000.0).abs() < 1e-3, "{}", vol(&mut s, m)),
        Err(e) => {
            assert!(e.to_string().contains("doesn't match"), "{e}");
            assert!(s.doc.body(shapecraft_doc::ItemId(m)).unwrap().is_mesh());
        }
    }
    // An exact body picked: Mesh to Solid doesn't go and convert some other mesh.
    let exact = s.execute("primitive", &json!({"kind": "box"})).unwrap().value["body"].as_u64().unwrap();
    s.execute("select", &json!({"picks": [{"kind": "body", "body": exact}]})).unwrap();
    assert!(s.execute("mesh_to_solid", &json!({})).is_err());
}
