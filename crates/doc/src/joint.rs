//! Joints (Assembly ▸ Joint): how bodies move against each other. A hinge turns its moving bodies about a line, a
//! slider moves them along one, and a rigid joint keeps them where they are against the base body, so they come along
//! when the base moves. The line is fixed to the base body (or to the world when there is none) and moves with it.

use glam::DVec3;
use serde::{Deserialize, Serialize};

use crate::ItemId;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    Hinge,
    Slider,
    Rigid,
}

impl JointKind {
    pub fn name(self) -> &'static str {
        match self {
            JointKind::Hinge => "hinge",
            JointKind::Slider => "slider",
            JointKind::Rigid => "rigid",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Joint {
    pub name: String,
    pub kind: JointKind,
    /// What the line is fixed to; `None`: the world.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base: Option<ItemId>,
    pub moving: Vec<ItemId>,
    pub origin: DVec3,
    /// A unit vector.
    pub axis: DVec3,
    /// Where the moving bodies may go (hinge: degrees, slider: mm from where the joint was made).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    /// Where they are now, in the same unit.
    #[serde(default)]
    pub value: f64,
}

impl Joint {
    /// Whether a joint read from a file can be used: a finite frame, sane limits, and bodies to move.
    pub fn valid(&self) -> bool {
        let lim = |v: Option<f64>| v.is_none_or(|v| v.is_finite() && v.abs() <= 1e7);
        !self.name.is_empty()
            && self.name.len() <= 200
            && !self.moving.is_empty()
            && self.moving.len() <= 10_000
            && self.base.is_none_or(|b| !self.moving.contains(&b))
            && self.origin.is_finite()
            && self.axis.is_finite()
            && (self.axis.length() - 1.0).abs() < 1e-6
            && lim(self.min)
            && lim(self.max)
            && self.min.zip(self.max).is_none_or(|(a, b)| a <= b)
            && self.value.is_finite()
    }
}
