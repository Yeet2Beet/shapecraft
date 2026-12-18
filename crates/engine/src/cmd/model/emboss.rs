//! Emboss Text: letters raised from (or engraved into) a flat face in one step, in an installed font. The letters'
//! outlines are the font's own lines and curves; a letter's holes (the inside of an O) stay open, and strokes that
//! overlap (as in variable fonts) are joined.

use glam::{DVec2, DVec3};
use serde_json::{Value, json};
use shapecraft_doc::text::{TextSeg, pieces_in};
use shapecraft_kernel::{BoolOp, PlanarCurve, PlaneFrame, Shape, SubShape};

use super::parts::{body_shape, direction, picked_face, size};
use super::set_body_shape;
use crate::cmd::CommandSpec;
use crate::{EngineError, Params, Result, Session};

pub(super) fn commands() -> Vec<CommandSpec> {
    vec![CommandSpec {
        id: "emboss_text",
        label: "Emboss Text",
        menu: "Print/Emboss Text",
        shortcut: None,
        help: "Raise letters from a flat face, or engrave them into it, in one step",
        params: r#"{"body": id, "face": n (a flat face; default: the selected face), "text": "…", "size": mm (10; the letters' height per em), "depth": mm (0.6; how far they stand out or go in), "engrave": false, "at": [x,y,z]? (the text's middle; default: the face's centre), "x": [x,y,z]? (which way the text reads; default: across the face, as seen from outside), "angle": degrees (0), "font": "family"?}"#,
        modifies: true,
        enabled: |s| s.doc.bodies.iter().any(|b| !b.is_mesh()),
        run: emboss_text,
    }]
}

/// A piece of an outline, sampled, for telling which contours lie inside which.
fn samples(seg: &TextSeg) -> Vec<DVec2> {
    let n = 6;
    (0..n)
        .map(|i| {
            let t = i as f64 / n as f64;
            match *seg {
                TextSeg::Line(a, b) => a.lerp(b, t),
                TextSeg::Quad(a, c, b) => a * (1.0 - t).powi(2) + c * 2.0 * t * (1.0 - t) + b * t * t,
                TextSeg::Cubic(a, c0, c1, b) => {
                    let u = 1.0 - t;
                    a * u.powi(3) + c0 * 3.0 * u * u * t + c1 * 3.0 * u * t * t + b * t.powi(3)
                }
            }
        })
        .collect()
}

fn inside(poly: &[DVec2], p: DVec2) -> bool {
    let mut c = false;
    for (a, b) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            c = !c;
        }
    }
    c
}

fn emboss_text(s: &mut Session, p: &Params) -> Result<Value> {
    let (body, face) = picked_face(s, p)?;
    let shape = body_shape(s, body)?;
    let plane = s.kernel.face_plane(&shape, face)?.ok_or_else(|| EngineError::NotAvailable("text goes on a flat face".into()))?;
    let n = plane.normal.try_normalize().ok_or_else(|| EngineError::NotAvailable("the face has no normal".into()))?;
    let text = p.opt_str("text").ok_or_else(|| EngineError::NotAvailable("type the text to emboss (\"text\")".into()))?;
    if text.trim().is_empty() || text.chars().count() > 500 {
        return Err(EngineError::BadParams("text: 1 to 500 characters".into()));
    }
    let em = size(p, "size", 10.0)?;
    let depth = size(p, "depth", 0.6)?;
    let engrave = p.bool_or("engrave", false);
    let angle = p.f64_or("angle", 0.0)?;
    if !angle.is_finite() {
        return Err(EngineError::BadParams("angle must be a finite number".into()));
    }
    // Upright faces: along the face so the letters stand up; flat ones: along X (or Y).
    let across = if n.z.abs() < 0.9 {
        DVec3::Z.cross(n)
    } else if n.x.abs() < 0.9 {
        DVec3::X
    } else {
        DVec3::Y
    };
    let hint = direction(p, "x", across)?;
    let x = (hint - n * hint.dot(n)).try_normalize().ok_or_else(|| EngineError::BadParams("'x' must not point out of the face".into()))?;
    let y = n.cross(x);
    let center = if p.has("at") {
        let at = p.vec3("at")?;
        at - n * (at - plane.origin).dot(n)
    } else {
        let c = s.kernel.measure(&shape, SubShape::Face(face))?.1;
        c - n * (c - plane.origin).dot(n)
    };
    let contours = pieces_in(p.opt_str("font"), text, DVec2::ZERO, em, angle.to_radians());
    if contours.is_empty() {
        return Err(EngineError::NotAvailable("no font to write with (or the text has no letters)".into()));
    }
    let polys: Vec<Vec<DVec2>> = contours.iter().map(|c| c.iter().flat_map(samples).collect()).collect();
    // Centred on `center`.
    let (mut lo, mut hi) = (DVec2::splat(f64::MAX), DVec2::splat(f64::MIN));
    for q in polys.iter().flatten() {
        lo = lo.min(*q);
        hi = hi.max(*q);
    }
    let mid = (lo + hi) / 2.0;
    // Raised: from just under the face out; engraved: from just above it in.
    let (start, along) = if engrave { (n * 0.01, -n * (depth + 0.01)) } else { (-n * 0.01, n * (depth + 0.01)) };
    let frame = PlaneFrame { origin: center + start, x, y };
    let at = |q: DVec2| frame.origin + x * (q.x - mid.x) + y * (q.y - mid.y);
    // The font's filled side: the way the biggest outline runs (outlines one way are ink, the other way holes). Drawn
    // from the outside in, so a hole takes out what is under it and a letter inside a hole (®) comes back.
    let area = |poly: &[DVec2]| poly.iter().zip(poly.iter().cycle().skip(1)).map(|(a, b)| a.perp_dot(*b)).sum::<f64>() / 2.0;
    let areas: Vec<f64> = polys.iter().map(|q| area(q)).collect();
    let ink = areas.iter().copied().max_by(|a, b| a.abs().total_cmp(&b.abs())).unwrap_or(1.0).signum();
    let depth_of: Vec<usize> = polys
        .iter()
        .enumerate()
        .map(|(i, poly)| polys.iter().enumerate().filter(|(j, other)| *j != i && inside(other, poly[0])).count())
        .collect();
    let mut order: Vec<usize> = (0..contours.len()).collect();
    order.sort_by_key(|i| depth_of[*i]);
    let mut letters: Option<Shape> = None;
    for i in order {
        let curves: Vec<PlanarCurve> = contours[i]
            .iter()
            .map(|seg| match *seg {
                TextSeg::Line(a, b) => PlanarCurve::Line { a: at(a), b: at(b) },
                TextSeg::Quad(a, c, b) => PlanarCurve::BSpline { poles: vec![at(a), at(c), at(b)] },
                TextSeg::Cubic(a, c0, c1, b) => PlanarCurve::BSpline { poles: vec![at(a), at(c0), at(c1), at(b)] },
            })
            .collect();
        let Some(region) = s.kernel.planar_regions(frame, &curves)?.into_iter().next() else { continue };
        let prism = s.kernel.prism(&region, along)?;
        letters = match (letters.take(), areas[i].signum() == ink) {
            (None, true) => Some(prism),
            (None, false) => None,
            (Some(l), true) => Some(s.kernel.boolean(BoolOp::Union, &l, &prism)?),
            (Some(l), false) => Some(s.kernel.boolean(BoolOp::Subtract, &l, &prism)?),
        };
    }
    let letters = letters.ok_or_else(|| EngineError::NotAvailable("the text has no letters to emboss".into()))?;
    // All of the letters must stand on the face (raised: their thin foot inside the body; engraved: all but that foot).
    let whole = s.kernel.mass_props(&letters)?.volume;
    let common = s.kernel.boolean(BoolOp::Intersect, &shape, &letters).and_then(|c| s.kernel.mass_props(&c)).map_or(0.0, |m| m.volume);
    let share = if engrave { depth / (depth + 0.01) } else { 0.01 / (depth + 0.01) };
    if common.is_nan() || common < whole * share * 0.9 {
        return Err(EngineError::NotAvailable("the letters don't fit on the face: make them smaller or move them onto it".into()));
    }
    let before = s.kernel.mass_props(&shape)?.volume;
    let out = s.kernel.boolean(if engrave { BoolOp::Subtract } else { BoolOp::Union }, &shape, &letters)?;
    let after = s.kernel.mass_props(&out)?.volume;
    if (after - before).abs() < 1e-6 {
        return Err(EngineError::NotAvailable("the letters don't reach the body: put them on one of its faces".into()));
    }
    set_body_shape(s, body, out)?;
    s.selection.clear();
    let (w, h) = (hi - lo).into();
    Ok(json!({ "body": body.0, "width": w, "height": h, "volume_mm3": (after - before).abs(), "engraved": engrave }))
}
