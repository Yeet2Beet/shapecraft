//! Assembly: joints between bodies. Joint makes one (hinge, slider or rigid), Move Joint turns or slides its bodies to
//! a value within its limits (and everything joined to them comes along), Joints lists them and Delete Joint removes
//! one. Motion Check sweeps a joint through its range when given `"joint"`.

use std::collections::BTreeSet;

use glam::DVec3;
use serde_json::{Value, json};
use shapecraft_doc::{ItemId, Joint, JointKind};
use shapecraft_kernel::Axis;

use super::{selected_bodies, set_body_shape};
use crate::cmd::CommandSpec;
use crate::{EngineError, Params, Result, Session};

pub(super) fn commands() -> Vec<CommandSpec> {
    vec![
        CommandSpec {
            id: "joint",
            label: "Joint",
            menu: "Assembly/Joint",
            shortcut: None,
            help: "Join bodies so they move together: a hinge turns them about a line, a slider moves them along one, a rigid joint keeps them on their base",
            params: r#"{"kind": "hinge"|"slider"|"rigid" (hinge), "base": id? (what the line is fixed to; default: the world), "moving": [ids] (default: the selected bodies but the base), "origin": [x,y,z] (a point on the line), "axis": [x,y,z] (the line's direction; hinge: turning right-handed about it), "min": n?, "max": n? (limits: degrees or mm from where it is now), "name": "…"?}"#,
            modifies: true,
            enabled: has_bodies,
            run: joint,
        },
        CommandSpec {
            id: "joint_move",
            label: "Move Joint",
            menu: "Assembly/Move Joint",
            shortcut: None,
            help: "Turn a hinge or slide a slider to a value within its limits; the bodies joined to it come along",
            params: r#"{"joint": "name", "value": n (degrees or mm from where the joint was made) | "by": n (from where it is now)}"#,
            modifies: true,
            enabled: has_joints,
            run: joint_move,
        },
        CommandSpec {
            id: "joint_delete",
            label: "Delete Joint",
            menu: "Assembly/Delete Joint",
            shortcut: None,
            help: "Remove a joint; its bodies stay where they are",
            params: r#"{"joint": "name"}"#,
            modifies: true,
            enabled: has_joints,
            run: joint_delete,
        },
        CommandSpec {
            id: "joints",
            label: "Joints",
            menu: "Assembly/Joints",
            shortcut: None,
            help: "The joints: what each one moves, about or along which line, its limits and where it is now",
            params: "{}",
            modifies: false,
            enabled: |_| true,
            run: list,
        },
    ]
}

fn has_bodies(s: &Session) -> bool {
    s.doc.bodies.iter().any(|b| !b.is_mesh())
}

fn has_joints(s: &Session) -> bool {
    !s.doc.joints.is_empty()
}

fn describe(j: &Joint) -> Value {
    json!({
        "name": j.name, "kind": j.kind.name(), "base": j.base.map(|b| b.0), "moving": j.moving.iter().map(|b| b.0).collect::<Vec<_>>(),
        "origin": j.origin.to_array(), "axis": j.axis.to_array(), "min": j.min, "max": j.max, "value": j.value,
        "unit": match j.kind { JointKind::Hinge => "degrees", JointKind::Slider => "mm", JointKind::Rigid => "" },
    })
}

fn list(s: &mut Session, _p: &Params) -> Result<Value> {
    Ok(json!({ "joints": s.doc.joints.iter().map(describe).collect::<Vec<_>>() }))
}

fn exact_body(s: &Session, id: ItemId) -> Result<()> {
    match s.doc.body(id) {
        None => Err(EngineError::BadParams(format!("no body {}", id.0))),
        Some(b) if b.is_mesh() => {
            Err(EngineError::NotAvailable(format!("{} is a mesh; Mesh to Solid makes it an exact body first", b.name)))
        }
        Some(_) => Ok(()),
    }
}

fn limit(p: &Params, key: &str) -> Result<Option<f64>> {
    if !p.has(key) {
        return Ok(None);
    }
    let v = p.f64(key)?;
    if !(v.is_finite() && v.abs() <= 1e7) {
        return Err(EngineError::BadParams(format!("'{key}' must be a finite number")));
    }
    Ok(Some(v))
}

fn joint(s: &mut Session, p: &Params) -> Result<Value> {
    let kind = match p.opt_str("kind").unwrap_or("hinge") {
        "hinge" => JointKind::Hinge,
        "slider" => JointKind::Slider,
        "rigid" => JointKind::Rigid,
        k => return Err(EngineError::BadParams(format!("kind: hinge, slider or rigid, not '{k}'"))),
    };
    let base = if p.has("base") { Some(p.id("base")?) } else { None };
    let moving: Vec<ItemId> = if p.has("moving") {
        if p.raw("moving").is_some_and(Value::is_u64) { vec![p.id("moving")?] } else { p.ids("moving")? }
    } else {
        selected_bodies(s).into_iter().filter(|b| Some(*b) != base).collect()
    };
    let moving: Vec<ItemId> = moving.into_iter().collect::<BTreeSet<_>>().into_iter().collect();
    if moving.is_empty() {
        return Err(EngineError::NotAvailable("select the bodies the joint moves (or give \"moving\")".into()));
    }
    if let Some(b) = base {
        exact_body(s, b)?;
        if moving.contains(&b) {
            return Err(EngineError::BadParams("the base can't be one of the bodies it moves".into()));
        }
    }
    for id in &moving {
        exact_body(s, *id)?;
    }
    let (origin, axis) = if kind == JointKind::Rigid {
        (if p.has("origin") { p.vec3("origin")? } else { DVec3::ZERO }, if p.has("axis") { p.vec3("axis")? } else { DVec3::Z })
    } else {
        if !p.has("origin") || !p.has("axis") {
            return Err(EngineError::NotAvailable(format!("say where the {}'s line is (\"origin\" and \"axis\")", kind.name())));
        }
        (p.vec3("origin")?, p.vec3("axis")?)
    };
    let axis = axis.try_normalize().ok_or_else(|| EngineError::BadParams("'axis' must not be zero".into()))?;
    let (min, max) = (limit(p, "min")?, limit(p, "max")?);
    if let (Some(a), Some(b)) = (min, max)
        && a > b
    {
        return Err(EngineError::BadParams("min must not be above max".into()));
    }
    if min.is_some_and(|m| m > 0.0) || max.is_some_and(|m| m < 0.0) {
        return Err(EngineError::BadParams("the limits must include 0 (where the bodies are now)".into()));
    }
    let name = match p.opt_str("name") {
        Some(n) if n.trim().is_empty() || n.len() > 200 => return Err(EngineError::BadParams("name: 1 to 200 characters".into())),
        Some(n) if s.doc.joints.iter().any(|j| j.name == n.trim()) => {
            return Err(EngineError::BadParams(format!("there is a joint named {} already", n.trim())));
        }
        Some(n) => n.trim().to_string(),
        None => (1..).map(|i| format!("Joint {i}")).find(|n| !s.doc.joints.iter().any(|j| &j.name == n)).unwrap_or_default(),
    };
    let j = Joint { name, kind, base, moving, origin, axis, min, max, value: 0.0 };
    // A loop (a body moving its own base, through other joints) would have no answer to where things go.
    let mut all = s.doc.joints.clone();
    all.push(j.clone());
    if let Some(b) = j.base
        && carried(&all, all.len() - 1).0.contains(&b)
    {
        return Err(EngineError::NotAvailable("the joints would go round in a loop: the base would move itself".into()));
    }
    s.doc.joints.push(j.clone());
    Ok(describe(&j))
}

/// What moving joint `k` carries along: the bodies (its own and, through joints based on them, theirs) and the other
/// joints whose line moves with them.
fn carried(joints: &[Joint], k: usize) -> (BTreeSet<ItemId>, Vec<usize>) {
    let mut bodies: BTreeSet<ItemId> = joints[k].moving.iter().copied().collect();
    let mut lines = Vec::new();
    loop {
        let before = (bodies.len(), lines.len());
        for (i, j) in joints.iter().enumerate() {
            if i != k && !lines.contains(&i) && j.base.is_some_and(|b| bodies.contains(&b)) {
                lines.push(i);
                bodies.extend(j.moving.iter().copied());
            }
        }
        if (bodies.len(), lines.len()) == before {
            return (bodies, lines);
        }
    }
}

pub(super) fn find(s: &Session, p: &Params) -> Result<usize> {
    let Some(name) = p.opt_str("joint") else {
        let names: Vec<&str> = s.doc.joints.iter().map(|j| j.name.as_str()).collect();
        return Err(EngineError::NotAvailable(format!("say which joint (\"joint\": {})", names.join(", "))));
    };
    s.doc.joints.iter().position(|j| j.name == name).ok_or_else(|| EngineError::BadParams(format!("no joint named {name}")))
}

/// The motion of joint `k` from where it is now to `to`, as one rigid move.
#[derive(Clone, Copy)]
pub(super) enum Motion {
    Turn(Axis, f64),
    Slide(DVec3),
}

impl Motion {
    pub(super) fn of(j: &Joint, to: f64) -> Motion {
        match j.kind {
            JointKind::Hinge => Motion::Turn(Axis::new(j.origin, j.axis), (to - j.value).to_radians()),
            _ => Motion::Slide(j.axis * (to - j.value)),
        }
    }

    pub(super) fn shape(self, s: &Session, shape: &shapecraft_kernel::Shape) -> Result<shapecraft_kernel::Shape> {
        Ok(match self {
            Motion::Turn(axis, a) => s.kernel.rotate(shape, axis, a)?,
            Motion::Slide(by) => s.kernel.translate(shape, by)?,
        })
    }

    fn point(self, p: DVec3) -> DVec3 {
        match self {
            Motion::Turn(axis, a) => axis.origin + glam::DQuat::from_axis_angle(axis.dir.normalize(), a) * (p - axis.origin),
            Motion::Slide(by) => p + by,
        }
    }

    fn dir(self, d: DVec3) -> DVec3 {
        match self {
            Motion::Turn(axis, a) => (glam::DQuat::from_axis_angle(axis.dir.normalize(), a) * d).normalize(),
            Motion::Slide(_) => d,
        }
    }
}

/// Checks `to` against joint `k`'s kind and limits.
pub(super) fn check_value(j: &Joint, to: f64) -> Result<()> {
    if j.kind == JointKind::Rigid {
        return Err(EngineError::NotAvailable(format!("{} is rigid: it doesn't move", j.name)));
    }
    if !to.is_finite() || to.abs() > 1e7 {
        return Err(EngineError::BadParams("the value must be a finite number".into()));
    }
    if j.min.is_some_and(|m| to < m - 1e-9) || j.max.is_some_and(|m| to > m + 1e-9) {
        let unit = if j.kind == JointKind::Hinge { "°" } else { " mm" };
        let f = |v: Option<f64>| v.map_or("…".to_string(), |v| format!("{v}{unit}"));
        return Err(EngineError::NotAvailable(format!("{} goes from {} to {}", j.name, f(j.min), f(j.max))));
    }
    Ok(())
}

/// The bodies joint `k` moves, with everything joined to them. A mesh among them is refused rather than left behind.
pub(super) fn moved_bodies(s: &Session, k: usize) -> Result<Vec<ItemId>> {
    let ids: Vec<ItemId> = carried(&s.doc.joints, k).0.into_iter().filter(|id| s.doc.body(*id).is_some()).collect();
    if let Some(b) = ids.iter().filter_map(|id| s.doc.body(*id)).find(|b| b.is_mesh()) {
        return Err(EngineError::NotAvailable(format!(
            "{} moves with {} but is a mesh; Mesh to Solid makes it an exact body",
            b.name, s.doc.joints[k].name
        )));
    }
    Ok(ids)
}

/// Body `id` was moved by `m` (Move, Rotate, Align, Scale, Mirror): the lines of the joints based on it go along.
pub(crate) fn carry_lines(s: &mut Session, id: ItemId, m: &glam::DMat4) {
    for j in s.doc.joints.iter_mut().filter(|j| j.base == Some(id)) {
        let (o, d) = (m.transform_point3(j.origin), m.transform_vector3(j.axis));
        if o.is_finite()
            && let Some(d) = d.try_normalize()
        {
            j.origin = o;
            j.axis = d;
        }
    }
}

fn joint_move(s: &mut Session, p: &Params) -> Result<Value> {
    let k = find(s, p)?;
    let j = s.doc.joints[k].clone();
    let to = if p.has("by") {
        j.value + p.f64("by")?
    } else if p.has("value") {
        p.f64("value")?
    } else {
        return Err(EngineError::NotAvailable(format!("say where {} goes (\"value\" or \"by\")", j.name)));
    };
    check_value(&j, to)?;
    let motion = Motion::of(&j, to);
    let (_, lines) = carried(&s.doc.joints, k);
    let bodies = moved_bodies(s, k)?;
    if bodies.is_empty() {
        return Err(EngineError::NotAvailable(format!("the bodies of {} are gone", j.name)));
    }
    for id in &bodies {
        let shape = s.doc.body(*id).map(|b| b.shape.clone()).ok_or_else(|| EngineError::BadParams(format!("no body {}", id.0)))?;
        let moved = motion.shape(s, &shape)?;
        set_body_shape(s, *id, moved)?;
    }
    for i in lines {
        let l = &mut s.doc.joints[i];
        l.origin = motion.point(l.origin);
        l.axis = motion.dir(l.axis);
    }
    s.doc.joints[k].value = to;
    Ok(json!({ "joint": j.name, "value": to, "moved": bodies.iter().map(|b| b.0).collect::<Vec<_>>() }))
}

fn joint_delete(s: &mut Session, p: &Params) -> Result<Value> {
    let k = find(s, p)?;
    let j = s.doc.joints.remove(k);
    Ok(json!({ "deleted": j.name }))
}
