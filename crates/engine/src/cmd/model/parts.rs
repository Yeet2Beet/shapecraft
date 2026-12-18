//! Helpers for printed parts: Hole (metric screws: clearance, tap or heat-set insert, counterbore or countersink),
//! a part library (box with lid, standoff, snap hook, print-in-place hinge), Split with Connectors (pins or dowels
//! across a cut), Mesh to Solid (an STL's triangles as an exact body), and Motion Check (does a part turning or
//! sliding run into another?).

use std::f64::consts::TAU;

use glam::DVec3;
use serde_json::{Value, json};
use shapecraft_doc::{ItemId, Pick};
use shapecraft_kernel::{Axis, BoolOp, EdgeCurve, HealOptions, PlanarCurve, PlaneFrame, Shape};

use super::{add_body, put_result, selected_bodies, set_body_shape};
use crate::cmd::CommandSpec;
use crate::{EngineError, Params, Result, Session};

/// Sizes are capped (mm), as Primitives caps them.
const MAX_SIZE: f64 = 1e5;

pub(super) fn commands() -> Vec<CommandSpec> {
    vec![
        CommandSpec {
            id: "hole",
            label: "Hole",
            menu: "Print/Hole",
            shortcut: None,
            help: "A screw hole on a flat face: clearance, tapped or for a heat-set insert, plain, counterbored or countersunk",
            params: r#"{"body": id, "face": n (a flat face; default: the selected face), "at": [x,y,z]? (default: the face's centre), "points": [[x,y,z], …]? (several holes), "size": "M2"|"M2.5"|"M3"|"M4"|"M5"|"M6"|"M8"|"M10" (M3), "fit": "clearance"|"tap"|"insert" (clearance: the screw slides through; tap: it cuts its own thread; insert: a heat-set insert), "kind": "simple"|"counterbore"|"countersink" (simple), "diameter": mm? (instead of the size's), "depth": mm? (default: through; insert: the insert's length + 1), "extra": mm (0; added to every diameter, for printers that print holes small)}"#,
            modifies: true,
            enabled: has_exact_bodies,
            run: hole,
        },
        CommandSpec {
            id: "part",
            label: "Part Library",
            menu: "Print/Part Library",
            shortcut: None,
            help: "A ready part with its sizes: a box with a lid, a standoff, a snap hook, a print-in-place hinge (with its joint), or a threaded ISO bolt or nut",
            params: r#"{"kind": "box_with_lid"|"standoff"|"snap_hook"|"hinge"|"bolt"|"nut" (box_with_lid), "at": [x,y,z] (0,0,0), "body": id? (standoff, snap_hook: joined to this body),
 box_with_lid: "length" (60), "width" (40), "height" (30), "wall" (2), "radius" (3; corners seen from above), "lip" (4; how far the lid reaches in), "clearance" (default: the project variable print_clearance, else 0.2; between lip and walls); the lid lies beside the box, lip up
 standoff: "height" (8), "size": "M3", "fit": "tap"|"insert"|"clearance" (tap), "diameter"? (outside; default: the hole and 1.6 mm round it), "normal": [x,y,z] (up)
 snap_hook: "length" (15), "thickness" (1.6), "width" (6), "overhang" (1), "hook" (3; height of the hook), "x": [x,y,z] (where the hook points; +X), "normal": [x,y,z] (up)
 bolt: "size": "M2".."M20" (M8), "length" (20; the shank), "head" (the ISO head height), "normal": [x,y,z] (the shank's way; up), "clearance" (default: half print_clearance, else 0.1; the thread shrinks by it)
 nut: "size" (M8), "height" (the ISO nut height), "clearance" (default: half print_clearance, else 0.1; the thread grows by it)
 hinge: "length" (40), "diameter" (6; knuckles), "pin" (3), "leaf" (15; each leaf's width), "thickness" (2), "knuckles" (5), "clearance" (default: twice print_clearance, else 0.4)}"#,
            modifies: true,
            enabled: |_| true,
            run: part,
        },
        CommandSpec {
            id: "split_connect",
            label: "Split with Connectors",
            menu: "Print/Split with Connectors",
            shortcut: None,
            help: "Cut a body in two with a plane and add pins or dowel holes across the cut, so the pieces print apart and fit together",
            params: r#"{"body": id (default: the selected body), "origin": [x,y,z] (default: the body's middle), "normal": [x,y,z] (default Z), "kind": "pin"|"dowel" (pin: on one piece, a hole in the other; dowel: holes in both and loose dowels), "count": n (2), "points": [[x,y,z], …]? (default: spread out where they fit), "diameter" (5), "length" (10; across the cut, half each side), "clearance" (default: print_clearance, else 0.2)}"#,
            modifies: true,
            enabled: has_exact_bodies,
            run: split_connect,
        },
        CommandSpec {
            id: "mesh_to_solid",
            label: "Mesh to Solid",
            menu: "Print/Mesh to Solid",
            shortcut: None,
            help: "Turn a closed mesh body (an STL, OBJ or 3MF) into an exact body, flat areas merged into faces, so Fillet, Shell and Hole work on it",
            params: r#"{"body": id (default: the selected mesh body)}"#,
            modifies: true,
            enabled: |s| s.doc.bodies.iter().any(|b| b.is_mesh()),
            run: mesh_to_solid,
        },
        CommandSpec {
            id: "motion_check",
            label: "Motion Check",
            menu: "Print/Motion Check",
            shortcut: None,
            help: "Turn or slide a body step by step and report where it runs into others (a lid that must open, a part that must slide)",
            params: r#"{"body": id (default: the selected body), "origin": [x,y,z], "axis": [x,y,z] (turn about this line) | "by": [x,y,z] (slide this far), "from": 0, "to": 90 (degrees; slide: 0..1 of "by"), "steps": 18, "against": [ids]? (default: every other visible body), "tolerance": 0.001 (mm³ of overlap that still counts as touching)} | {"joint": "name" (sweep a joint, with all it carries), "from"?, "to"? (default: its limits), "steps", "against"?, "tolerance"}"#,
            modifies: false,
            enabled: has_exact_bodies,
            run: motion_check,
        },
    ]
}

fn has_exact_bodies(s: &Session) -> bool {
    s.doc.bodies.iter().any(|b| !b.is_mesh())
}

pub(super) fn size(p: &Params, key: &str, default: f64) -> Result<f64> {
    let v = p.f64_or(key, default)?;
    if !(v.is_finite() && v > 1e-6 && v <= MAX_SIZE) {
        return Err(EngineError::BadParams(format!("{key} must be more than zero (and at most {MAX_SIZE} mm)")));
    }
    Ok(v)
}

fn size0(p: &Params, key: &str, default: f64) -> Result<f64> {
    let v = p.f64_or(key, default)?;
    if !(v.is_finite() && (0.0..=MAX_SIZE).contains(&v)) {
        return Err(EngineError::BadParams(format!("{key} must be zero or more")));
    }
    Ok(v)
}

/// The project variable the fit tools take their clearance from (set it to what Print ▸ Fit Test showed works).
pub(crate) const CLEARANCE_VAR: &str = "print_clearance";

/// The clearance a part is made with: the one given, else `factor` times the project's `print_clearance`, else `default`.
/// Parts that turn (a hinge) take twice the clearance of parts that only fit together. Taken from the variable, the
/// step is recorded with it written out ("2 * print_clearance"), so changing the variable rebuilds the part.
fn clearance(s: &mut Session, p: &Params, factor: f64, default: f64) -> Result<f64> {
    let check = |c: f64| {
        if c.is_finite() && (0.0..=5.0).contains(&c) {
            Ok(c)
        } else {
            Err(EngineError::BadParams("the clearance must be 0 to 5 mm".into()))
        }
    };
    if p.has("clearance") {
        return check(size0(p, "clearance", default)?);
    }
    let Some(v) = s.doc.variables.iter().find(|v| v.name == CLEARANCE_VAR) else { return Ok(default) };
    let c = shapecraft_doc::expr::eval(&v.expr, &s.doc.variables).map_err(|e| EngineError::BadParams(format!("{CLEARANCE_VAR}: {e}")))?;
    let c = check(c)? * factor;
    let mut logged = p.all().clone();
    if let Some(o) = logged.as_object_mut() {
        let expr = if factor == 1.0 { CLEARANCE_VAR.to_string() } else { format!("{factor} * {CLEARANCE_VAR}") };
        o.insert("clearance".into(), json!(expr));
        s.log_params = Some(logged);
    }
    Ok(c)
}

fn point(p: &Params, key: &str, default: DVec3) -> Result<DVec3> {
    let v = if p.has(key) { p.vec3(key)? } else { default };
    if !v.is_finite() || v.abs().max_element() > 1e9 {
        return Err(EngineError::BadParams(format!("{key} must be finite")));
    }
    Ok(v)
}

pub(super) fn direction(p: &Params, key: &str, default: DVec3) -> Result<DVec3> {
    let v = point(p, key, default)?.normalize_or_zero();
    if v == DVec3::ZERO {
        return Err(EngineError::BadParams(format!("{key} can't be zero")));
    }
    Ok(v)
}

pub(super) fn body_shape(s: &Session, id: ItemId) -> Result<Shape> {
    let b = s.doc.body(id).ok_or_else(|| EngineError::BadParams(format!("no body {}", id.0)))?;
    if b.is_mesh() {
        return Err(EngineError::NotAvailable(format!("{} is a mesh body: Mesh to Solid makes it an exact one first", b.name)));
    }
    Ok(b.shape.clone())
}

/// A solid of revolution from a profile given as (radius, height) pairs about the line through `at` along `up`.
fn turned(s: &Session, at: DVec3, up: DVec3, profile: &[(f64, f64)]) -> Result<Shape> {
    let u = up.any_orthonormal_vector();
    let pts: Vec<DVec3> = profile.iter().map(|&(r, h)| at + u * r + up * h).collect();
    Ok(s.kernel.revolve_polygon(&pts, Axis::new(at, up), TAU)?)
}

/// A cylinder from `a` to `b`.
fn rod(s: &Session, a: DVec3, b: DVec3, radius: f64) -> Result<Shape> {
    let d = b - a;
    turned(s, a, d.normalize(), &[(0.0, 0.0), (radius, 0.0), (radius, d.length()), (0.0, d.length())])
}

fn volume(s: &Session, shape: &Shape) -> f64 {
    s.kernel.mass_props(shape).map_or(0.0, |m| m.volume)
}

/// How much of `a` and `b` overlap: 0 when their boxes don't, or nothing is shared. A kernel that can't tell is an
/// error, never a "no overlap" (touching faces are where booleans most often fail, and where it matters).
fn overlap(s: &Session, a: &Shape, b: &Shape) -> Result<f64> {
    let (ba, bb) = (s.kernel.bounds(a)?, s.kernel.bounds(b)?);
    if ba.min.cmpgt(bb.max).any() || bb.min.cmpgt(ba.max).any() {
        return Ok(0.0);
    }
    let common = s.kernel.boolean(BoolOp::Intersect, a, b)?;
    // Nothing shared: an empty result, with no box.
    if s.kernel.bounds(&common).is_err() {
        return Ok(0.0);
    }
    Ok(s.kernel.mass_props(&common)?.volume.max(0.0))
}

/// Whether `probe` lies wholly inside `shape` (what it shares with it is all of it).
fn fits_inside(s: &Session, shape: &Shape, probe: &Shape) -> bool {
    let want = volume(s, probe);
    overlap(s, shape, probe).is_ok_and(|v| (v - want).abs() < want * 1e-4)
}

/// Rounds the edges that run along `dir` (a box's corners seen from above).
fn round_edges_along(s: &Session, shape: Shape, dir: DVec3, radius: f64) -> Result<Shape> {
    if radius <= 1e-6 {
        return Ok(shape);
    }
    let n = s.kernel.edge_count(&shape)?;
    let along: Vec<u32> = (0..n)
        .filter(|&e| {
            matches!(s.kernel.edge_curve(&shape, e).map(EdgeCurve::recognized), Ok(EdgeCurve::Line { a, b }) if (b - a).normalize_or_zero().dot(dir).abs() > 0.999)
        })
        .collect();
    if along.is_empty() {
        return Ok(shape);
    }
    Ok(s.kernel.fillet_edges(&shape, &along, radius)?)
}

// ---------------------------------------------------------------------------------------------------------------
// Hole

/// A metric screw as a printed part takes it (mm). Clearance: ISO 273 medium. Tap: the core a self-tapping screw
/// cuts into plastic. Insert: a heat-set insert's hole and depth (its length + 1), as the usual makers give them.
/// Counterbore: diameter and depth for a socket head (ISO 4762). Countersink: the 90° cone's top diameter.
struct Screw {
    name: &'static str,
    clearance: f64,
    tap: f64,
    insert: Option<(f64, f64)>,
    counterbore: (f64, f64),
    countersink: f64,
}

const SCREWS: &[Screw] = &[
    Screw { name: "M2", clearance: 2.4, tap: 1.6, insert: Some((3.2, 5.0)), counterbore: (4.4, 2.4), countersink: 4.4 },
    Screw { name: "M2.5", clearance: 2.9, tap: 2.05, insert: Some((3.6, 6.7)), counterbore: (5.4, 2.9), countersink: 5.0 },
    Screw { name: "M3", clearance: 3.4, tap: 2.5, insert: Some((4.0, 6.7)), counterbore: (6.5, 3.4), countersink: 6.9 },
    Screw { name: "M4", clearance: 4.5, tap: 3.3, insert: Some((5.6, 9.1)), counterbore: (8.0, 4.4), countersink: 9.2 },
    Screw { name: "M5", clearance: 5.5, tap: 4.2, insert: Some((6.4, 10.5)), counterbore: (10.0, 5.4), countersink: 11.5 },
    Screw { name: "M6", clearance: 6.6, tap: 5.0, insert: Some((8.0, 13.7)), counterbore: (11.0, 6.4), countersink: 13.7 },
    Screw { name: "M8", clearance: 9.0, tap: 6.8, insert: None, counterbore: (15.0, 8.6), countersink: 18.3 },
    Screw { name: "M10", clearance: 11.0, tap: 8.5, insert: None, counterbore: (18.0, 10.6), countersink: 22.7 },
];

fn screw(name: &str) -> Result<&'static Screw> {
    SCREWS.iter().find(|s| s.name.eq_ignore_ascii_case(name)).ok_or_else(|| {
        EngineError::BadParams(format!("no screw size '{name}' (one of {})", SCREWS.iter().map(|s| s.name).collect::<Vec<_>>().join(", ")))
    })
}

/// The hole's diameter for a screw and fit, and the depth an insert needs.
fn fit_diameter(sc: &Screw, fit: &str) -> Result<(f64, Option<f64>)> {
    Ok(match fit {
        "clearance" => (sc.clearance, None),
        "tap" => (sc.tap, None),
        "insert" => {
            let (d, depth) = sc.insert.ok_or_else(|| EngineError::BadParams(format!("no heat-set insert size for {}", sc.name)))?;
            (d, Some(depth))
        }
        other => return Err(EngineError::BadParams(format!("fit is clearance, tap or insert, not '{other}'"))),
    })
}

/// The face a hole goes on: `body` + `face`, else the selected face.
pub(super) fn picked_face(s: &Session, p: &Params) -> Result<(ItemId, u32)> {
    let only = p.opt_id("body");
    if let Some(body) = only
        && p.has("face")
    {
        return Ok((body, p.f64("face")? as u32));
    }
    s.selection
        .iter()
        .find_map(|pick| match *pick {
            Pick::Face { body, face } if only.is_none_or(|b| b == body) => Some((body, face)),
            _ => None,
        })
        .ok_or_else(|| {
            EngineError::NotAvailable(match only {
                Some(b) => format!("say which face of body {} the hole goes on (\"face\")", b.0),
                None => "select a flat face to put the hole on".into(),
            })
        })
}

fn hole(s: &mut Session, p: &Params) -> Result<Value> {
    let (body, face) = picked_face(s, p)?;
    let shape = body_shape(s, body)?;
    let plane = s.kernel.face_plane(&shape, face)?.ok_or_else(|| EngineError::NotAvailable("a hole goes on a flat face".into()))?;
    let n = plane.normal.normalize();
    let sc = screw(p.opt_str("size").unwrap_or("M3"))?;
    let fit = p.opt_str("fit").unwrap_or("clearance");
    let kind = p.opt_str("kind").unwrap_or("simple");
    let extra = p.f64_or("extra", 0.0)?;
    if !(extra.is_finite() && (-1.0..=5.0).contains(&extra)) {
        return Err(EngineError::BadParams("extra must be between -1 and 5 mm".into()));
    }
    let (fit_d, insert_depth) = fit_diameter(sc, fit)?;
    let d = if p.has("diameter") { size(p, "diameter", fit_d)? } else { fit_d } + extra;
    let bb = s.kernel.bounds(&shape)?;
    let through = (bb.max - bb.min).length() * 2.0 + 10.0;
    let depth = if p.has("depth") { size(p, "depth", 1.0)? } else { insert_depth.unwrap_or(through) };
    let r = d / 2.0;
    // From half a millimetre above the face, so the cut opens cleanly.
    let above = -0.5;
    let profile: Vec<(f64, f64)> = match kind {
        "simple" => vec![(0.0, above), (r, above), (r, depth), (0.0, depth)],
        "counterbore" => {
            if fit == "insert" {
                return Err(EngineError::BadParams("an insert's hole has no counterbore".into()));
            }
            let (cd, cdepth) = sc.counterbore;
            let cr = (cd + extra) / 2.0;
            if cdepth >= depth {
                return Err(EngineError::BadParams("the hole must be deeper than its counterbore".into()));
            }
            vec![(0.0, above), (cr, above), (cr, cdepth), (r, cdepth), (r, depth), (0.0, depth)]
        }
        "countersink" => {
            if fit == "insert" {
                return Err(EngineError::BadParams("an insert's hole has no countersink".into()));
            }
            let cr = (sc.countersink + extra) / 2.0;
            // 90°: the cone narrows by as much as it goes down.
            let cone = (cr - r).max(0.0);
            if cone >= depth {
                return Err(EngineError::BadParams("the hole must be deeper than its countersink".into()));
            }
            vec![(0.0, above), (cr - above, above), (r, cone), (r, depth), (0.0, depth)]
        }
        other => return Err(EngineError::BadParams(format!("kind is simple, counterbore or countersink, not '{other}'"))),
    };
    let centres: Vec<DVec3> = if p.has("points") {
        let pts: Vec<[f64; 3]> = p.parse("points")?;
        pts.into_iter().map(DVec3::from).collect()
    } else {
        vec![point(p, "at", plane.origin)?]
    };
    if centres.is_empty() || centres.len() > 500 || centres.iter().any(|c| !c.is_finite()) {
        return Err(EngineError::BadParams("points: 1 to 500 finite points".into()));
    }
    let mut tools = Vec::new();
    for c in &centres {
        // Onto the face's plane, so a point a hair off still starts at the surface.
        let on = *c - n * (*c - plane.origin).dot(n);
        tools.push(turned(s, on, -n, &profile)?);
    }
    let before = volume(s, &shape);
    let cut = s.kernel.boolean_many(BoolOp::Subtract, &shape, &tools)?;
    let removed = before - volume(s, &cut);
    if removed.is_nan() || removed <= 1e-9 {
        return Err(EngineError::NotAvailable("the hole doesn't go into the body there".into()));
    }
    set_body_shape(s, body, cut)?;
    s.selection.clear();
    Ok(
        json!({ "body": body.0, "holes": centres.len(), "diameter": d, "depth": if depth >= through { Value::Null } else { json!(depth) }, "size": sc.name, "fit": fit, "kind": kind }),
    )
}

// ---------------------------------------------------------------------------------------------------------------
// Part library

fn part(s: &mut Session, p: &Params) -> Result<Value> {
    match p.opt_str("kind").unwrap_or("box_with_lid") {
        "box_with_lid" => box_with_lid(s, p),
        "standoff" => standoff(s, p),
        "snap_hook" => snap_hook(s, p),
        "hinge" => hinge(s, p),
        "bolt" => bolt_or_nut(s, p, true),
        "nut" => bolt_or_nut(s, p, false),
        other => Err(EngineError::BadParams(format!("kind is box_with_lid, standoff, snap_hook, hinge, bolt or nut, not '{other}'"))),
    }
}

/// ISO hex bolts and nuts (ISO 4017, ISO 4032): size, width across flats, head height, nut height.
const HEX: &[(&str, f64, f64, f64)] = &[
    ("M2", 4.0, 1.4, 1.6),
    ("M2.5", 5.0, 1.7, 2.0),
    ("M3", 5.5, 2.0, 2.4),
    ("M4", 7.0, 2.8, 3.2),
    ("M5", 8.0, 3.5, 4.7),
    ("M6", 10.0, 4.0, 5.2),
    ("M8", 13.0, 5.3, 6.8),
    ("M10", 16.0, 6.4, 8.4),
    ("M12", 18.0, 7.5, 10.8),
    ("M16", 24.0, 10.0, 14.8),
    ("M20", 30.0, 12.5, 18.0),
];

/// A hex bolt (head on `at`, the shank up along `normal`) or a hex nut, with a real ISO thread. Each gets half the print
/// clearance, so a printed bolt and nut together have all of it.
fn bolt_or_nut(s: &mut Session, p: &Params, bolt: bool) -> Result<Value> {
    let name = p.opt_str("size").unwrap_or("M8");
    let &(name, flats, head, nut_h) = HEX
        .iter()
        .find(|h| h.0 == name)
        .ok_or_else(|| EngineError::BadParams(format!("size: {}", HEX.iter().map(|h| h.0).collect::<Vec<_>>().join(", "))))?;
    let major: f64 = name[1..].parse().unwrap_or(8.0);
    let (at, up, x) = frame(p)?;
    let c = clearance(s, p, 0.5, 0.1)?;
    let hex_h = if bolt { size(p, "head", head)? } else { size(p, "height", nut_h)? };
    let len = size(p, "length", 20.0)?;
    let r = flats / 3f64.sqrt();
    let y = up.cross(x);
    let pts: Vec<(f64, f64)> = (0..6).map(|i| (i as f64 * TAU / 6.0).sin_cos()).map(|(sn, cs)| (r * cs, r * sn)).collect();
    // outline_prism centres the prism on its frame: lift the frame half the height.
    let hex = outline_prism(s, PlaneFrame { origin: at + up * (hex_h / 2.0), x, y }, &pts, hex_h)?;
    let shape = if bolt {
        let shank = rod(s, at + up * (hex_h - 0.01), at + up * (hex_h + len), major / 2.0)?;
        s.kernel.boolean(BoolOp::Union, &hex, &shank)?
    } else {
        let bore = rod(s, at - up, at + up * (hex_h + 1.0), major / 2.0)?;
        s.kernel.boolean(BoolOp::Subtract, &hex, &bore)?
    };
    let id = add_body(s, shape)?;
    // The cylinder to thread: the shank (outside) or the bore (inside), whichever is the size's diameter.
    let faces = s.kernel.face_count(&body_shape(s, id)?)?;
    let face = (0..faces)
        .filter_map(|f| super::thread::thread_face(s, id, f).map(|tf| (f, tf)))
        .find(|(_, tf)| tf.internal != bolt && (tf.radius * 2.0 - major).abs() < 1e-3)
        .map(|(_, tf)| tf);
    let Some(tf) = face else {
        s.doc.bodies.retain(|b| b.id != id);
        return Err(EngineError::NotAvailable("the thread's face wasn't found".into()));
    };
    let params = json!({ "size": name, "clearance": c });
    let threaded =
        super::thread::spec(&Params::new(&params), &tf).and_then(|spec| super::thread::thread_shape(s, &body_shape(s, id)?, &tf, &spec));
    match threaded {
        Ok(shape) => set_body_shape(s, id, shape)?,
        Err(e) => {
            s.doc.bodies.retain(|b| b.id != id);
            return Err(e);
        }
    }
    if let Some(b) = s.doc.body_mut(id) {
        b.name = if bolt { format!("Bolt {name}x{len}") } else { format!("Nut {name}") };
    }
    s.selection.clear();
    Ok(json!({ "body": id.0, "size": name, "clearance": c, "across_flats": flats }))
}

/// A box `l` × `w` × `h` standing on `base`, centred on it, its upright corners rounded.
fn rounded_block(s: &Session, base: DVec3, l: f64, w: f64, h: f64, radius: f64) -> Result<Shape> {
    let b = s.kernel.make_box(base - DVec3::new(l / 2.0, w / 2.0, 0.0), DVec3::new(l, w, h))?;
    round_edges_along(s, b, DVec3::Z, radius.min(l.min(w) / 2.0 - 0.01).max(0.0))
}

fn box_with_lid(s: &mut Session, p: &Params) -> Result<Value> {
    let at = point(p, "at", DVec3::ZERO)?;
    let (l, w, h) = (size(p, "length", 60.0)?, size(p, "width", 40.0)?, size(p, "height", 30.0)?);
    let wall = size(p, "wall", 2.0)?;
    let radius = size0(p, "radius", 3.0)?;
    let lip = size(p, "lip", 4.0)?;
    let clearance = clearance(s, p, 1.0, 0.2)?;
    if wall * 2.0 >= l.min(w) || wall >= h {
        return Err(EngineError::BadParams("the walls are too thick for this box".into()));
    }
    let inner_l = l - 2.0 * (wall + clearance);
    let inner_w = w - 2.0 * (wall + clearance);
    if inner_l <= 2.0 * wall || inner_w <= 2.0 * wall || lip >= h - wall {
        return Err(EngineError::BadParams("the lid's lip doesn't fit in this box".into()));
    }
    let outer = rounded_block(s, at, l, w, h, radius)?;
    let n = s.kernel.face_count(&outer)?;
    let top = (0..n)
        .find(|&f| {
            s.kernel.face_plane(&outer, f).ok().flatten().is_some_and(|fp| fp.normal.z > 0.999 && (fp.origin.z - (at.z + h)).abs() < 1e-6)
        })
        .ok_or_else(|| EngineError::NotAvailable("the box's top wasn't found".into()))?;
    let open = s.kernel.shell_corners(&outer, &[top], wall, false)?;
    // The lid beside the box, flat on the plate with its lip up: turned over, the lip goes into the box.
    let lid_at = at + DVec3::new(l + 10.0, 0.0, 0.0);
    let plate = rounded_block(s, lid_at, l, w, wall, radius)?;
    let lip_r = (radius - wall - clearance).max(0.0);
    let ring_out = rounded_block(s, lid_at + DVec3::Z * wall, inner_l, inner_w, lip, lip_r)?;
    let ring_in =
        rounded_block(s, lid_at + DVec3::Z * (wall - 0.5), inner_l - 2.0 * wall, inner_w - 2.0 * wall, lip + 1.0, (lip_r - wall).max(0.0))?;
    let ring = s.kernel.boolean(BoolOp::Subtract, &ring_out, &ring_in)?;
    let lid = s.kernel.boolean(BoolOp::Union, &plate, &ring)?;
    let box_id = add_body(s, open)?;
    let lid_id = add_body(s, lid)?;
    s.selection.clear();
    Ok(json!({ "body": box_id.0, "lid": lid_id.0, "bodies": [box_id.0, lid_id.0] }))
}

/// Joins `shape` to `body` when the params name one, else adds it as a new body.
fn add_or_join(s: &mut Session, p: &Params, shape: Shape) -> Result<ItemId> {
    match p.opt_id("body") {
        Some(id) => {
            let target = body_shape(s, id)?;
            let joined = s.kernel.boolean(BoolOp::Union, &target, &shape)?;
            set_body_shape(s, id, joined)?;
            Ok(id)
        }
        None => add_body(s, shape),
    }
}

fn standoff(s: &mut Session, p: &Params) -> Result<Value> {
    let at = point(p, "at", DVec3::ZERO)?;
    let up = direction(p, "normal", DVec3::Z)?;
    let h = size(p, "height", 8.0)?;
    let sc = screw(p.opt_str("size").unwrap_or("M3"))?;
    let fit = p.opt_str("fit").unwrap_or("tap");
    let (hd, insert_depth) = fit_diameter(sc, fit)?;
    let outer = if p.has("diameter") { size(p, "diameter", 1.0)? } else { hd + 3.2 };
    if outer <= hd + 0.8 {
        return Err(EngineError::BadParams(format!("the standoff must be wider than its {hd} mm hole")));
    }
    let (rh, ro) = (hd / 2.0, outer / 2.0);
    let hole = insert_depth.map_or(h, |d| d.min(h));
    // A little into the body below, so joining it makes one solid.
    let sink = if p.has("body") { 0.2 } else { 0.0 };
    let profile = if hole >= h {
        vec![(rh, -sink), (ro, -sink), (ro, h), (rh, h)]
    } else {
        vec![(0.0, -sink), (ro, -sink), (ro, h), (rh, h), (rh, h - hole), (0.0, h - hole)]
    };
    let shape = turned(s, at, up, &profile)?;
    let id = add_or_join(s, p, shape)?;
    s.selection.clear();
    Ok(json!({ "body": id.0, "hole": hd, "outside": outer }))
}

/// A frame at `at` with up `n` and `x` turned square to it.
fn frame(p: &Params) -> Result<(DVec3, DVec3, DVec3)> {
    let at = point(p, "at", DVec3::ZERO)?;
    let n = direction(p, "normal", DVec3::Z)?;
    let hint = direction(p, "x", if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y })?;
    let mut x = (hint - n * hint.dot(n)).normalize_or_zero();
    if x == DVec3::ZERO {
        x = n.any_orthonormal_vector();
    }
    Ok((at, n, x))
}

/// A closed outline (frame coordinates) pulled `depth` along the frame's normal, from `-depth / 2`.
fn outline_prism(s: &Session, frame: PlaneFrame, pts: &[(f64, f64)], depth: f64) -> Result<Shape> {
    let normal = frame.x.cross(frame.y).normalize();
    let at = |&(u, v): &(f64, f64)| frame.origin + frame.x * u + frame.y * v - normal * (depth / 2.0);
    let curves: Vec<PlanarCurve> =
        pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| PlanarCurve::Line { a: at(a), b: at(b) }).collect();
    let shifted = PlaneFrame { origin: frame.origin - normal * (depth / 2.0), ..frame };
    let face = s
        .kernel
        .planar_regions(shifted, &curves)?
        .into_iter()
        .next()
        .ok_or_else(|| EngineError::NotAvailable("the outline doesn't close".into()))?;
    Ok(s.kernel.prism(&face, normal * depth)?)
}

fn snap_hook(s: &mut Session, p: &Params) -> Result<Value> {
    let (at, up, x) = frame(p)?;
    let len = size(p, "length", 15.0)?;
    let t = size(p, "thickness", 1.6)?;
    let w = size(p, "width", 6.0)?;
    let o = size(p, "overhang", 1.0)?;
    let hook = size(p, "hook", 3.0)?;
    if hook >= len {
        return Err(EngineError::BadParams("the hook must be shorter than the arm".into()));
    }
    // Side view: the arm up from the base, the catch's flat face holding, its slope leading in.
    let sink = if p.has("body") { 0.2 } else { 0.0 };
    let outline = [(0.0, -sink), (t, -sink), (t, len - hook), (t + o, len - hook), (t, len), (0.0, len)];
    let shape = outline_prism(s, PlaneFrame { origin: at, x, y: up }, &outline, w)?;
    let id = add_or_join(s, p, shape)?;
    s.selection.clear();
    Ok(json!({ "body": id.0 }))
}

fn hinge(s: &mut Session, p: &Params) -> Result<Value> {
    let at = point(p, "at", DVec3::ZERO)?;
    let len = size(p, "length", 40.0)?;
    let d = size(p, "diameter", 6.0)?;
    let pin = size(p, "pin", d / 2.0)?;
    let leaf = size(p, "leaf", 15.0)?;
    let t = size(p, "thickness", 2.0)?;
    let c = clearance(s, p, 2.0, 0.4)?;
    if c <= 1e-6 {
        return Err(EngineError::BadParams("a hinge needs some clearance to turn".into()));
    }
    let k = p.f64_or("knuckles", 5.0)?;
    if !(k.is_finite() && (2.0..=40.0).contains(&k)) {
        return Err(EngineError::BadParams("knuckles: 2 to 40".into()));
    }
    let k = k as usize;
    let r = d / 2.0;
    if pin / 2.0 + c >= r - 0.6 {
        return Err(EngineError::BadParams("the pin is too thick for the knuckles".into()));
    }
    if t > r {
        return Err(EngineError::BadParams("the leaves can't be thicker than half the knuckles".into()));
    }
    let seg = len / k as f64;
    if seg <= 2.0 * c + 0.8 {
        return Err(EngineError::BadParams("the knuckles are too short for the clearance".into()));
    }
    // Along X, the pin's axis at the knuckles' height; leaf A at -Y with the even knuckles and the pin, B at +Y.
    let axis_at = |x: f64| at + DVec3::new(x, 0.0, r);
    let mut a = s.kernel.make_box(at + DVec3::new(0.0, -(r + c) - leaf, 0.0), DVec3::new(len, leaf, t))?;
    let mut b = s.kernel.make_box(at + DVec3::new(0.0, r + c, 0.0), DVec3::new(len, leaf, t))?;
    for i in 0..k {
        let (x0, x1) = (i as f64 * seg + c / 2.0, (i + 1) as f64 * seg - c / 2.0);
        let (x0, x1) = (if i == 0 { 0.0 } else { x0 }, if i + 1 == k { len } else { x1 });
        let knuckle = rod(s, axis_at(x0), axis_at(x1), r)?;
        let side = if i % 2 == 0 { -1.0 } else { 1.0 };
        // The web joining the knuckle to its leaf.
        let web_y = if side < 0.0 { -(r + c) } else { 0.0 };
        let web = s.kernel.make_box(at + DVec3::new(x0, web_y, 0.0), DVec3::new(x1 - x0, r + c, t))?;
        let piece = s.kernel.boolean(BoolOp::Union, &knuckle, &web)?;
        if side < 0.0 {
            a = s.kernel.boolean(BoolOp::Union, &a, &piece)?;
        } else {
            let bore = rod(s, axis_at(x0 - 1.0), axis_at(x1 + 1.0), pin / 2.0 + c)?;
            let piece = s.kernel.boolean(BoolOp::Subtract, &piece, &bore)?;
            b = s.kernel.boolean(BoolOp::Union, &b, &piece)?;
        }
    }
    // The pin runs through every knuckle, part of leaf A, and turns freely in B's bores.
    let pin_rod = rod(s, axis_at(0.0), axis_at(len), pin / 2.0)?;
    a = s.kernel.boolean(BoolOp::Union, &a, &pin_rod)?;
    let a_id = add_body(s, a)?;
    let b_id = add_body(s, b)?;
    s.selection.clear();
    // Leaf B turns on the pin: from flat (0°) up and over onto leaf A (180°).
    let name = (1..).map(|i| format!("Hinge {i}")).find(|n| !s.doc.joints.iter().any(|j| &j.name == n)).unwrap_or_default();
    s.doc.joints.push(shapecraft_doc::Joint {
        name: name.clone(),
        kind: shapecraft_doc::JointKind::Hinge,
        base: Some(a_id),
        moving: vec![b_id],
        origin: axis_at(0.0),
        axis: DVec3::X,
        min: Some(0.0),
        max: Some(180.0),
        value: 0.0,
    });
    Ok(json!({ "bodies": [a_id.0, b_id.0], "clearance": c, "joint": name }))
}

// ---------------------------------------------------------------------------------------------------------------
// Split with Connectors

fn one_body(s: &Session, p: &Params, what: &str) -> Result<ItemId> {
    if p.has("body") {
        return p.id("body");
    }
    selected_bodies(s).first().copied().ok_or_else(|| EngineError::NotAvailable(format!("select a body to {what}")))
}

fn split_connect(s: &mut Session, p: &Params) -> Result<Value> {
    let body = one_body(s, p, "split")?;
    let shape = body_shape(s, body)?;
    let bb = s.kernel.bounds(&shape)?;
    let origin = point(p, "origin", (bb.min + bb.max) / 2.0)?;
    let n = direction(p, "normal", DVec3::Z)?;
    let kind = p.opt_str("kind").unwrap_or("pin");
    if kind != "pin" && kind != "dowel" {
        return Err(EngineError::BadParams(format!("kind is pin or dowel, not '{kind}'")));
    }
    let dia = size(p, "diameter", 5.0)?;
    let len = size(p, "length", 10.0)?;
    let c = clearance(s, p, 1.0, 0.2)?;
    let count = p.f64_or("count", 2.0)?;
    if !(count.is_finite() && (1.0..=50.0).contains(&count)) {
        return Err(EngineError::BadParams("count: 1 to 50".into()));
    }
    let count = count as usize;
    let half = len / 2.0;
    let hole_r = dia / 2.0 + c;
    let pieces = s.kernel.split_by_plane(&shape, origin, n)?;
    if pieces.len() != 2 {
        return Err(EngineError::NotAvailable(format!(
            "the plane cuts the body into {} pieces; Split with Connectors needs two",
            pieces.len()
        )));
    }
    let side = |sh: &Shape| s.kernel.mass_props(sh).map_or(0.0, |m| (m.centroid - origin).dot(n));
    let (below, above) =
        if side(&pieces[0]) < side(&pieces[1]) { (pieces[0].clone(), pieces[1].clone()) } else { (pieces[1].clone(), pieces[0].clone()) };
    // Where the connectors go: given, else spread over the places where one (and a wall round it) fits both pieces.
    let points: Vec<DVec3> = if p.has("points") {
        let pts: Vec<[f64; 3]> = p.parse("points")?;
        if pts.is_empty() || pts.len() > 50 {
            return Err(EngineError::BadParams("points: 1 to 50".into()));
        }
        let pts: Vec<DVec3> = pts.into_iter().map(|q| DVec3::from(q) - n * (DVec3::from(q) - origin).dot(n)).collect();
        for q in &pts {
            let probe = rod(s, *q - n * (half + c + 1.2), *q + n * (half + c + 1.2), dia / 2.0 + c + 1.2)?;
            if !q.is_finite() || !fits_inside(s, &shape, &probe) {
                return Err(EngineError::NotAvailable(format!(
                    "a connector at [{:.1}, {:.1}, {:.1}] doesn't fit inside the body (with 1.2 mm round it)",
                    q.x, q.y, q.z
                )));
            }
        }
        pts
    } else {
        let wall = 1.2;
        let probe_r = dia / 2.0 + c + wall;
        let u = n.any_orthonormal_vector();
        let v = n.cross(u);
        let corners = [bb.min, bb.max, DVec3::new(bb.min.x, bb.max.y, bb.min.z), DVec3::new(bb.max.x, bb.min.y, bb.max.z)];
        let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
        for cn in corners.iter().flat_map(|a| [*a, DVec3::new(a.x, a.y, bb.max.z + bb.min.z - a.z)]) {
            let d = cn - origin;
            (u0, u1, v0, v1) = (u0.min(d.dot(u)), u1.max(d.dot(u)), v0.min(d.dot(v)), v1.max(d.dot(v)));
        }
        let steps = 12;
        let mut fits = Vec::new();
        for i in 0..steps {
            for j in 0..steps {
                let q = origin
                    + u * (u0 + (u1 - u0) * (i as f64 + 0.5) / steps as f64)
                    + v * (v0 + (v1 - v0) * (j as f64 + 0.5) / steps as f64);
                let probe = rod(s, q - n * (half + c + wall), q + n * (half + c + wall), probe_r)?;
                if fits_inside(s, &shape, &probe) {
                    fits.push(q);
                }
            }
        }
        if fits.is_empty() {
            return Err(EngineError::NotAvailable(
                "no connector of this size fits across the cut; try a smaller diameter or length".into(),
            ));
        }
        // The first farthest from the middle of the fits, then each the farthest from those chosen.
        let mid = fits.iter().copied().sum::<DVec3>() / fits.len() as f64;
        let mut chosen: Vec<DVec3> = Vec::new();
        while chosen.len() < count.min(fits.len()) {
            let next = fits
                .iter()
                .copied()
                .filter(|q| !chosen.contains(q))
                .max_by(|a, b| {
                    let score = |q: &DVec3| {
                        if chosen.is_empty() { q.distance(mid) } else { chosen.iter().map(|c| c.distance(*q)).fold(f64::MAX, f64::min) }
                    };
                    score(a).total_cmp(&score(b))
                })
                .ok_or_else(|| EngineError::NotAvailable("no place left for a connector".into()))?;
            if chosen.iter().any(|q| q.distance(next) < 2.0 * hole_r + 2.0) {
                break;
            }
            chosen.push(next);
        }
        chosen
    };
    let mut lower = below;
    let mut upper = above;
    let mut dowels = Vec::new();
    for q in &points {
        let into_upper = rod(s, *q - n * 0.01, *q + n * (half + c), hole_r)?;
        match kind {
            "pin" => {
                // The pin stands on the lower piece's cut face, a hair into it so they join, and fits the upper's hole.
                let pin = rod(s, *q - n * 0.2, *q + n * half, dia / 2.0)?;
                lower = s.kernel.boolean(BoolOp::Union, &lower, &pin)?;
                upper = s.kernel.boolean(BoolOp::Subtract, &upper, &into_upper)?;
            }
            _ => {
                let into_lower = rod(s, *q - n * (half + c), *q + n * 0.01, hole_r)?;
                lower = s.kernel.boolean(BoolOp::Subtract, &lower, &into_lower)?;
                upper = s.kernel.boolean(BoolOp::Subtract, &upper, &into_upper)?;
                dowels.push(*q);
            }
        }
    }
    set_body_shape(s, body, lower)?;
    let upper_id = add_body(s, upper)?;
    // Loose dowels lie beside the part, one per hole pair.
    let mut dowel_ids = Vec::new();
    for (i, _) in dowels.iter().enumerate() {
        let at = DVec3::new(bb.max.x + 10.0 + i as f64 * (dia + 5.0), bb.min.y, bb.min.z);
        let dowel = rod(s, at, at + DVec3::Z * len, dia / 2.0)?;
        dowel_ids.push(add_body(s, dowel)?.0);
    }
    s.selection.clear();
    Ok(json!({
        "bodies": [body.0, upper_id.0],
        "dowels": dowel_ids,
        "points": points.iter().map(|q| [q.x, q.y, q.z]).collect::<Vec<_>>(),
    }))
}

// ---------------------------------------------------------------------------------------------------------------
// Mesh to Solid

fn mesh_to_solid(s: &mut Session, p: &Params) -> Result<Value> {
    let id = if p.has("body") {
        p.id("body")?
    } else {
        let picked = selected_bodies(s);
        if picked.is_empty() {
            // Nothing picked: the project's mesh body, when it has just one.
            let meshes: Vec<ItemId> = s.doc.bodies.iter().filter(|b| b.is_mesh()).map(|b| b.id).collect();
            match meshes[..] {
                [one] => one,
                [] => return Err(EngineError::NotAvailable("there's no mesh body to turn into a solid".into())),
                _ => return Err(EngineError::NotAvailable("select the mesh body to turn into a solid".into())),
            }
        } else {
            picked
                .into_iter()
                .find(|b| s.doc.body(*b).is_some_and(|b| b.is_mesh()))
                .ok_or_else(|| EngineError::NotAvailable("the selected bodies are already exact: select a mesh body".into()))?
        }
    };
    let b = s.doc.body(id).ok_or_else(|| EngineError::BadParams(format!("no body {}", id.0)))?;
    let facets = b.facets.clone().ok_or_else(|| EngineError::NotAvailable(format!("{} is already an exact body", b.name)))?;
    if !facets.is_closed() {
        return Err(EngineError::NotAvailable(format!("{} has holes in its surface; only a closed mesh becomes a solid", b.name)));
    }
    let triangles = facets.triangle_count();
    if triangles > 200_000 {
        return Err(EngineError::NotAvailable(format!("{triangles} triangles is too many to turn into faces (at most 200 000)")));
    }
    let sewn = s.kernel.shape_from_mesh(&facets.points, &facets.flat_indices())?;
    // Sewn again and cleaned with every option: without the sewing, Fillet fails on the faces this makes.
    let (solid, cut) = s.kernel.heal_within(&sewn, HealOptions::ALL, 60.0)?;
    if cut != 0 {
        return Err(EngineError::NotAvailable(format!(
            "{triangles} triangles took longer than a minute to clean up; a mesh with fewer triangles converts"
        )));
    }
    let faces = s.kernel.face_count(&solid)?;
    let v = volume(s, &solid);
    // The solid must hold all of the mesh: a second part or an inner cavity that didn't come along is refused.
    let want = facets.area_volume().1.unwrap_or(0.0).abs();
    if v.is_nan() || v <= 0.0 || (v - want).abs() > want * 0.005 + 1e-6 {
        return Err(EngineError::NotAvailable(format!(
            "the solid ({v:.1} mm³) doesn't match the mesh ({want:.1} mm³); a mesh of several parts or with inner cavities doesn't convert"
        )));
    }
    put_result(s, id, solid, false)?;
    s.selection.clear();
    Ok(json!({ "body": id.0, "triangles": triangles, "faces": faces, "volume_mm3": v }))
}

// ---------------------------------------------------------------------------------------------------------------
// Motion Check

/// Motion Check along a joint: its bodies (and those joined to them) at each step from `from` to `to`.
fn joint_check(s: &mut Session, p: &Params) -> Result<Value> {
    use super::joints;
    let k = joints::find(s, p)?;
    let j = s.doc.joints[k].clone();
    let steps = p.f64_or("steps", 18.0)?;
    if !(steps.is_finite() && (1.0..=360.0).contains(&steps)) {
        return Err(EngineError::BadParams("steps: 1 to 360".into()));
    }
    let steps = steps as usize;
    let tolerance = p.f64_or("tolerance", 1e-3)?.max(0.0);
    let from = if p.has("from") { p.f64("from")? } else { j.min.unwrap_or(j.value) };
    let to = if p.has("to") {
        p.f64("to")?
    } else {
        j.max.ok_or_else(|| EngineError::BadParams(format!("{} has no upper limit: say how far (\"to\")", j.name)))?
    };
    joints::check_value(&j, from)?;
    joints::check_value(&j, to)?;
    let bodies = joints::moved_bodies(s, k)?;
    let shapes: Vec<Shape> = bodies.iter().map(|id| body_shape(s, *id)).collect::<Result<_>>()?;
    let others: Vec<ItemId> = if p.has("against") {
        p.ids("against")?.into_iter().filter(|id| !bodies.contains(id)).collect()
    } else {
        s.doc.bodies.iter().filter(|b| !bodies.contains(&b.id) && b.visible && !b.is_mesh()).map(|b| b.id).collect()
    };
    let other_shapes: Vec<(ItemId, Shape)> = others.iter().map(|id| Ok((*id, body_shape(s, *id)?))).collect::<Result<_>>()?;
    let mut hits = Vec::new();
    let mut first = None;
    for i in 0..=steps {
        let at = from + (to - from) * i as f64 / steps as f64;
        let motion = joints::Motion::of(&j, at);
        for (mine, shape) in bodies.iter().zip(&shapes) {
            let moved = motion.shape(s, shape)?;
            for (id, other) in &other_shapes {
                let v = overlap(s, &moved, other).map_err(|e| {
                    EngineError::NotAvailable(format!("the check couldn't tell whether body {} touches body {} at {at}: {e}", mine.0, id.0))
                })?;
                if v > tolerance {
                    first.get_or_insert(at);
                    hits.push(json!({ "at": at, "body": mine.0, "with": id.0, "volume_mm3": v }));
                }
            }
        }
    }
    let unit = if j.kind == shapecraft_doc::JointKind::Hinge { "degrees" } else { "mm" };
    Ok(
        json!({ "joint": j.name, "from": from, "to": to, "clear": hits.is_empty(), "first_collision": first, "collisions": hits, "unit": unit }),
    )
}

fn motion_check(s: &mut Session, p: &Params) -> Result<Value> {
    if p.has("joint") {
        return joint_check(s, p);
    }
    let body = one_body(s, p, "move")?;
    let shape = body_shape(s, body)?;
    let steps = p.f64_or("steps", 18.0)?;
    if !(steps.is_finite() && (1.0..=360.0).contains(&steps)) {
        return Err(EngineError::BadParams("steps: 1 to 360".into()));
    }
    let steps = steps as usize;
    let tolerance = p.f64_or("tolerance", 1e-3)?.max(0.0);
    let others: Vec<ItemId> = if p.has("against") {
        p.ids("against")?
    } else {
        s.doc.bodies.iter().filter(|b| b.id != body && b.visible && !b.is_mesh()).map(|b| b.id).collect()
    };
    let other_shapes: Vec<(ItemId, Shape)> = others.iter().map(|id| Ok((*id, body_shape(s, *id)?))).collect::<Result<_>>()?;
    let slide = p.has("by");
    let (origin, axis, by) = if slide {
        (DVec3::ZERO, DVec3::Z, point(p, "by", DVec3::ZERO)?)
    } else {
        let bb = s.kernel.bounds(&shape)?;
        (point(p, "origin", (bb.min + bb.max) / 2.0)?, direction(p, "axis", DVec3::X)?, DVec3::ZERO)
    };
    let (from, to) = (p.f64_or("from", 0.0)?, p.f64_or("to", if slide { 1.0 } else { 90.0 })?);
    if !(from.is_finite() && to.is_finite()) {
        return Err(EngineError::BadParams("from and to must be finite".into()));
    }
    let mut hits = Vec::new();
    let mut first = None;
    for i in 0..=steps {
        let at = from + (to - from) * i as f64 / steps as f64;
        let moved =
            if slide { s.kernel.translate(&shape, by * at)? } else { s.kernel.rotate(&shape, Axis::new(origin, axis), at.to_radians())? };
        for (id, other) in &other_shapes {
            let v = overlap(s, &moved, other)
                .map_err(|e| EngineError::NotAvailable(format!("the check couldn't tell whether it touches body {} at {at}: {e}", id.0)))?;
            if v > tolerance {
                first.get_or_insert(at);
                hits.push(json!({ "at": at, "with": id.0, "volume_mm3": v }));
            }
        }
    }
    Ok(
        json!({ "body": body.0, "clear": hits.is_empty(), "first_collision": first, "collisions": hits, "unit": if slide { "fraction of by" } else { "degrees" } }),
    )
}
