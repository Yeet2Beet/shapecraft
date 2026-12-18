//! Joints, threaded bolts and nuts, the remembered print clearance, and Emboss Text.

use glam::DVec3;
use serde_json::{Value, json};
use shapecraft_kernel::BoolOp;

use super::session;
use crate::Session;

fn id(v: &Value, key: &str) -> u64 {
    v[key].as_u64().unwrap_or_else(|| panic!("no {key} in {v}"))
}

fn bounds(s: &Session, id: u64) -> (DVec3, DVec3) {
    let b = s.kernel.bounds(&s.doc.body(shapecraft_doc::ItemId(id)).unwrap().shape).unwrap();
    (b.min, b.max)
}

fn volume(s: &Session, id: u64) -> f64 {
    s.kernel.mass_props(&s.doc.body(shapecraft_doc::ItemId(id)).unwrap().shape).unwrap().volume
}

fn overlap(s: &Session, a: u64, b: u64) -> f64 {
    let (a, b) = (&s.doc.body(shapecraft_doc::ItemId(a)).unwrap().shape, &s.doc.body(shapecraft_doc::ItemId(b)).unwrap().shape);
    s.kernel.boolean(BoolOp::Intersect, a, b).map_or(0.0, |c| s.kernel.mass_props(&c).map_or(0.0, |m| m.volume))
}

fn close(a: DVec3, b: DVec3) -> bool {
    a.distance(b) < 1e-6
}

fn top_face(s: &mut Session, body: u64) -> u64 {
    let v = s.execute("inspect", &json!({"body": body})).unwrap().value;
    v["bodies"][0]["faces"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|f| f["planar"] == json!(true) && f["normal"][2].as_f64().unwrap() > 0.999)
        .max_by(|a, b| a["center"][2].as_f64().unwrap().total_cmp(&b["center"][2].as_f64().unwrap()))
        .unwrap()["face"]
        .as_u64()
        .unwrap()
}

#[test]
fn a_hinge_part_comes_with_its_joint_and_turns_within_it() {
    let mut s = session();
    let v = s.execute("part", &json!({"kind": "hinge"})).unwrap().value;
    assert_eq!(v["joint"], "Hinge 1");
    let b = v["bodies"][1].as_u64().unwrap();
    let flat = bounds(&s, b);
    let swept = s.execute("motion_check", &json!({"joint": "Hinge 1", "steps": 12})).unwrap().value;
    assert_eq!(swept["clear"], true, "{swept}");
    assert_eq!(swept["to"], 180.0);
    s.execute("joint_move", &json!({"joint": "Hinge 1", "value": 180})).unwrap();
    let over = bounds(&s, b);
    assert!(over.0.y < -10.0 && over.1.y < 3.0 + 1e-6 && over.1.z > 5.9, "leaf B lies over leaf A: {over:?}");
    let e = s.execute("joint_move", &json!({"joint": "Hinge 1", "by": 10})).unwrap_err().to_string();
    assert!(e.contains("0° to 180°"), "{e}");
    s.execute("joint_move", &json!({"joint": "Hinge 1", "value": 0})).unwrap();
    let back = bounds(&s, b);
    assert!(close(back.0, flat.0) && close(back.1, flat.1), "{back:?} vs {flat:?}");
    // Undo takes the move back too.
    s.execute("undo", &json!({})).unwrap();
    assert_eq!(s.doc.joints[0].value, 180.0);
}

#[test]
fn joined_bodies_come_along_and_loops_are_refused() {
    let mut s = session();
    let base = id(&s.execute("primitive", &json!({"kind": "box", "length": 10, "width": 10, "height": 2})).unwrap().value, "body");
    let arm = id(
        &s.execute("primitive", &json!({"kind": "box", "at": [20, 0, 0], "length": 20, "width": 4, "height": 2})).unwrap().value,
        "body",
    );
    let tip =
        id(&s.execute("primitive", &json!({"kind": "box", "at": [30, 0, 2], "length": 2, "width": 2, "height": 2})).unwrap().value, "body");
    s.execute("joint", &json!({"kind": "hinge", "base": base, "moving": [arm], "origin": [0, 0, 0], "axis": [0, 0, 1], "name": "Elbow"}))
        .unwrap();
    s.execute("joint", &json!({"kind": "rigid", "base": arm, "moving": tip})).unwrap();
    s.execute("joint", &json!({"kind": "slider", "base": arm, "moving": [], "origin": [0, 0, 0], "axis": [1, 0, 0]})).unwrap_err();
    let e = s.execute("joint", &json!({"kind": "rigid", "base": tip, "moving": [base]})).unwrap_err().to_string();
    assert!(e.contains("loop"), "{e}");
    let e = s
        .execute("joint", &json!({"kind": "hinge", "base": base, "moving": [base], "origin": [0, 0, 0], "axis": [0, 0, 1]}))
        .unwrap_err()
        .to_string();
    assert!(e.contains("base"), "{e}");
    let v = s.execute("joint_move", &json!({"joint": "Elbow", "value": 90})).unwrap().value;
    assert_eq!(v["moved"], json!([arm, tip]));
    let (lo, hi) = bounds(&s, tip);
    assert!(close((lo + hi) / 2.0, DVec3::new(0.0, 30.0, 3.0)), "the tip turned with the arm: {lo:?} {hi:?}");
    // A slider based on the arm slides along the arm's new direction.
    s.execute("joint", &json!({"kind": "slider", "base": arm, "moving": [tip], "origin": [0, 0, 0], "axis": [0, 1, 0], "min": -5, "max": 5, "name": "Rail"})).unwrap();
    s.execute("joint_move", &json!({"joint": "Elbow", "value": 0})).unwrap();
    assert!(close(s.doc.joints[2].axis, DVec3::X), "the rail turned back with the arm: {:?}", s.doc.joints[2].axis);
    s.execute("joint_move", &json!({"joint": "Rail", "value": 5})).unwrap();
    let (lo, hi) = bounds(&s, tip);
    assert!(close((lo + hi) / 2.0, DVec3::new(35.0, 0.0, 3.0)), "{lo:?} {hi:?}");
    s.execute("joint_move", &json!({"joint": "Joint 1", "value": 1})).unwrap_err();
    s.execute("joint_delete", &json!({"joint": "Rail"})).unwrap();
    assert_eq!(s.execute("joints", &json!({})).unwrap().value["joints"].as_array().unwrap().len(), 2);
}

#[test]
fn joints_are_saved_with_the_project() {
    let dir = std::env::temp_dir().join(format!("sc-joints-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let mut s = session();
    s.execute("part", &json!({"kind": "hinge"})).unwrap();
    s.execute("joint_move", &json!({"joint": "Hinge 1", "value": 45})).unwrap();
    shapecraft_doc::project::save(&s.doc, s.kernel.as_ref(), &dir).unwrap();
    let doc = shapecraft_doc::project::load(s.kernel.as_ref(), &dir).unwrap();
    assert_eq!(doc.joints, s.doc.joints);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_printed_bolt_turns_into_its_nut() {
    let mut s = session();
    let bolt = id(&s.execute("part", &json!({"kind": "bolt", "size": "M8", "length": 20})).unwrap().value, "body");
    // The nut, threaded onto the shank a whole number of turns up (the threads share one helix per axis line).
    let nut = id(&s.execute("part", &json!({"kind": "nut", "size": "M8", "at": [0, 0, 10]})).unwrap().value, "body");
    assert!(overlap(&s, bolt, nut) < 0.05, "the threads mesh: {}", overlap(&s, bolt, nut));
    assert!(s.doc.body(shapecraft_doc::ItemId(bolt)).unwrap().name.starts_with("Bolt M8"));
    // Made anywhere on that line it fits too; moved there half a turn off, it would run into the bolt.
    let other = id(&s.execute("part", &json!({"kind": "nut", "size": "M8", "at": [0, 0, 12.5]})).unwrap().value, "body");
    assert!(overlap(&s, bolt, other) < 0.05);
    let wrong = s.kernel.translate(&s.doc.body(shapecraft_doc::ItemId(nut)).unwrap().shape, DVec3::new(0.0, 0.0, 0.625)).unwrap();
    let b = &s.doc.body(shapecraft_doc::ItemId(bolt)).unwrap().shape;
    let v = s.kernel.boolean(BoolOp::Intersect, b, &wrong).map_or(0.0, |c| s.kernel.mass_props(&c).map_or(0.0, |m| m.volume));
    assert!(v > 1.0, "{v}");
    s.execute("part", &json!({"kind": "bolt", "size": "M7"})).unwrap_err();
}

#[test]
fn the_fit_tools_take_the_projects_print_clearance() {
    let mut s = session();
    let hinge = s.execute("part", &json!({"kind": "hinge"})).unwrap().value;
    assert_eq!(hinge["clearance"], 0.4);
    s.execute("set_variable", &json!({"name": "print_clearance", "value": "0.3 mm"})).unwrap();
    let hinge = s.execute("part", &json!({"kind": "hinge", "at": [0, 60, 0]})).unwrap().value;
    assert!((hinge["clearance"].as_f64().unwrap() - 0.6).abs() < 1e-9, "{hinge}");
    let nut = s.execute("part", &json!({"kind": "nut", "at": [60, 0, 0]})).unwrap().value;
    assert!((nut["clearance"].as_f64().unwrap() - 0.15).abs() < 1e-9, "{nut}");
    // Given outright, the clearance wins.
    let own = s.execute("part", &json!({"kind": "hinge", "at": [0, 120, 0], "clearance": 0.5})).unwrap().value;
    assert_eq!(own["clearance"], 0.5);
    s.execute("set_variable", &json!({"name": "print_clearance", "value": "9 mm"})).unwrap_err();
}

#[test]
fn emboss_text_raises_and_engraves_letters() {
    if !shapecraft_doc::text::available() {
        eprintln!("no font installed: skipped");
        return;
    }
    let mut s = session();
    let b = id(&s.execute("primitive", &json!({"kind": "box", "length": 60, "width": 20, "height": 5})).unwrap().value, "body");
    let before = volume(&s, b);
    let top = top_face(&mut s, b);
    let v = s.execute("emboss_text", &json!({"body": b, "face": top, "text": "OK", "size": 10, "depth": 1})).unwrap().value;
    let raised = volume(&s, b) - before;
    assert!((raised - v["volume_mm3"].as_f64().unwrap()).abs() < 1e-6 && raised > 10.0, "{v}");
    assert!((bounds(&s, b).1.z - 6.0).abs() < 1e-6, "the letters stand 1 mm proud");
    // The O keeps its hole: well under the area its outline encloses.
    let w = v["width"].as_f64().unwrap();
    assert!(raised < w * v["height"].as_f64().unwrap() * 0.6, "{raised}");
    let top = top_face(&mut s, b);
    let e = s.execute("emboss_text", &json!({"body": b, "face": top, "text": "far away", "at": [500, 0, 5]})).unwrap_err().to_string();
    assert!(e.contains("don't fit"), "{e}");
    let mid = volume(&s, b);
    let bottom = s.execute("inspect", &json!({"body": b})).unwrap().value["bodies"][0]["faces"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["planar"] == json!(true) && f["normal"][2].as_f64().unwrap() < -0.999)
        .unwrap()["face"]
        .as_u64()
        .unwrap();
    s.execute("emboss_text", &json!({"body": b, "face": bottom, "text": "-", "size": 4, "depth": 0.5, "engrave": true})).unwrap();
    assert!(volume(&s, b) < mid, "engraving takes material out");
}

#[test]
fn a_joint_follows_its_base_and_goes_with_it() {
    let mut s = session();
    let v = s.execute("part", &json!({"kind": "hinge"})).unwrap().value;
    let (a, b) = (v["bodies"][0].as_u64().unwrap(), v["bodies"][1].as_u64().unwrap());
    s.execute("translate", &json!({"items": [a, b], "by": [50, 0, 0]})).unwrap();
    assert!(close(s.doc.joints[0].origin, DVec3::new(50.0, 0.0, 3.0)), "{:?}", s.doc.joints[0].origin);
    s.execute("rotate", &json!({"items": [a, b], "origin": [0, 0, 0], "axis": [0, 0, 1], "angle": 90})).unwrap();
    assert!(close(s.doc.joints[0].axis, DVec3::Y), "{:?}", s.doc.joints[0].axis);
    // Still turning on its pin: folded over, leaf B lies on leaf A.
    let clear = s.execute("motion_check", &json!({"joint": "Hinge 1", "steps": 6})).unwrap().value;
    assert_eq!(clear["clear"], true, "{clear}");
    s.execute("delete", &json!({"items": [a]})).unwrap();
    assert!(s.doc.joints.is_empty(), "the joint went with its base");
}

#[test]
fn changing_the_print_clearance_rebuilds_the_parts_that_use_it() {
    let mut s = session();
    s.execute("set_variable", &json!({"name": "print_clearance", "value": "0.2 mm"})).unwrap();
    let lid = id(&s.execute("part", &json!({})).unwrap().value, "lid");
    let before = volume(&s, lid);
    s.execute("set_variable", &json!({"name": "print_clearance", "value": "0.5 mm"})).unwrap();
    let after = volume(&s, lid);
    assert!(after < before - 1.0, "a bigger clearance makes the lid's lip smaller: {before} -> {after}");
    s.execute("set_variable", &json!({"name": "print_clearance", "value": "9 mm"})).unwrap_err();
}

#[test]
fn text_on_an_upright_face_stands_upright() {
    if !shapecraft_doc::text::available() {
        return;
    }
    let mut s = session();
    let b = id(&s.execute("primitive", &json!({"kind": "box", "length": 40, "width": 40, "height": 40})).unwrap().value, "body");
    let v = s.execute("inspect", &json!({"body": b})).unwrap().value;
    let face = v["bodies"][0]["faces"].as_array().unwrap().iter().find(|f| f["normal"][1].as_f64().unwrap() > 0.999).unwrap()["face"]
        .as_u64()
        .unwrap();
    s.execute("emboss_text", &json!({"body": b, "face": face, "text": "T", "size": 20, "depth": 2})).unwrap();
    // The letter stands out of the +Y face (y 20..22); its bar is in the upper half (the face's centre is at z = 20).
    let body = s.doc.body(shapecraft_doc::ItemId(b)).unwrap().shape.clone();
    let part = |z0: f64| {
        let slab = s.kernel.make_box(DVec3::new(-30.0, 20.5, z0), DVec3::new(60.0, 5.0, 20.0)).unwrap();
        s.kernel.boolean(BoolOp::Intersect, &body, &slab).map_or(0.0, |c| s.kernel.mass_props(&c).map_or(0.0, |m| m.volume))
    };
    let (upper, lower) = (part(20.0), part(0.0));
    assert!(upper > lower * 1.3, "upper {upper}, lower {lower}");
}
