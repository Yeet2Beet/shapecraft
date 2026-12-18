//! 3D mice (3Dconnexion SpaceMouse, SpaceNavigator and their kin), read straight from the device over HID on
//! Windows, macOS and Linux: no 3Dconnexion driver needed. Tilting the cap orbits, pushing it sideways pans, pulling
//! or pushing it zooms. A thread finds the device (and finds it again after it's unplugged) and adds up what it
//! sends; each frame the viewport takes what came in since the last one.
//!
//! The reports (3Dconnexion's HID layout): report 1 carries the three translation axes, report 2 the three rotation
//! axes, each a little-endian i16 (about ±350 at full deflection); newer devices put all six in report 1 (12
//! bytes). Report 3 holds the buttons.

use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

/// 3Dconnexion's own vendor id, and Logitech's for the older devices.
const VENDOR_3DCONNEXION: u16 = 0x256f;
const VENDOR_LOGITECH: u16 = 0x046d;
/// Logitech-made 3Dconnexion devices: SpacePilot, SpaceNavigator (and for notebooks), SpaceExplorer, SpaceTraveler,
/// SpacePilot Pro, SpaceMouse Pro and SpaceMouse Wireless with its receiver (c603–c62f).
const LOGITECH_PRODUCTS: std::ops::RangeInclusive<u16> = 0xc603..=0xc62f;

/// Axis values below this (of about ±350) are the cap resting, not a push.
const DEAD_ZONE: f64 = 12.0;

/// Motion from the device: translation (x right, y towards the user, z up) and rotation about the same axes, summed
/// over the reports since the last take, with how many of each that was.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    pub t: [f64; 3],
    pub r: [f64; 3],
    pub t_reports: u32,
    pub r_reports: u32,
}

impl Motion {
    /// The average deflection per report, translation and rotation each over its own reports, with the dead zone
    /// taken off each axis.
    pub fn average(&self) -> Option<([f64; 3], [f64; 3])> {
        let avg = |sum: [f64; 3], n: u32| {
            sum.map(|v| {
                if n == 0 {
                    return 0.0;
                }
                let v = v / n as f64;
                if v.abs() < DEAD_ZONE { 0.0 } else { v - DEAD_ZONE * v.signum() }
            })
        };
        let (t, r) = (avg(self.t, self.t_reports), avg(self.r, self.r_reports));
        (t.iter().chain(&r).any(|v| *v != 0.0)).then_some((t, r))
    }
}

/// One HID report, as it changes the motion: `None` for reports that aren't motion (buttons, battery).
pub fn parse_report(data: &[u8]) -> Option<[Option<[i16; 3]>; 2]> {
    let axes = |b: &[u8]| -> Option<[i16; 3]> {
        let v = |i: usize| b.get(i..i + 2).map(|x| i16::from_le_bytes([x[0], x[1]]));
        Some([v(0)?, v(2)?, v(4)?])
    };
    match data.first()? {
        1 if data.len() >= 13 => Some([axes(&data[1..7]), axes(&data[7..13])]),
        1 => Some([axes(&data[1..]), None]),
        2 => Some([None, axes(&data[1..])]),
        _ => None,
    }
}

impl Motion {
    fn add(&mut self, report: [Option<[i16; 3]>; 2]) {
        if let Some(t) = report[0] {
            for (a, v) in self.t.iter_mut().zip(t) {
                *a += v as f64;
            }
            self.t_reports += 1;
        }
        if let Some(r) = report[1] {
            for (a, v) in self.r.iter_mut().zip(r) {
                *a += v as f64;
            }
            self.r_reports += 1;
        }
    }
}

struct Shared {
    motion: Mutex<Motion>,
    connected: Mutex<Option<String>>,
}

static SHARED: OnceLock<Arc<Shared>> = OnceLock::new();

/// Starts the reader the first time (`wake` asks for a frame when the cap moves) and takes the motion since the last
/// call. Off with `SHAPECRAFT_NO_SPACEMOUSE` set.
pub fn take(wake: impl Fn() + Send + Sync + 'static) -> Motion {
    let shared = SHARED.get_or_init(|| {
        let shared = Arc::new(Shared { motion: Mutex::new(Motion::default()), connected: Mutex::new(None) });
        if std::env::var_os("SHAPECRAFT_NO_SPACEMOUSE").is_none() {
            let s = shared.clone();
            let _ = std::thread::Builder::new().name("spacemouse".into()).spawn(move || reader(&s, &wake));
        }
        shared
    });
    shared.motion.lock().map(|mut m| std::mem::take(&mut *m)).unwrap_or_default()
}

/// The 3D mouse in use, by its name, while one is plugged in.
pub fn connected() -> Option<String> {
    SHARED.get().and_then(|s| s.connected.lock().ok().and_then(|c| c.clone()))
}

pub fn is_3d_mouse(vendor: u16, product: u16) -> bool {
    vendor == VENDOR_3DCONNEXION || (vendor == VENDOR_LOGITECH && LOGITECH_PRODUCTS.contains(&product))
}

fn reader(shared: &Shared, wake: &dyn Fn()) {
    let Ok(mut api) = hidapi::HidApi::new() else { return };
    loop {
        let found = api
            .device_list()
            .filter(|d| is_3d_mouse(d.vendor_id(), d.product_id()))
            // The motion interface: usage page Generic Desktop, usage Multi-axis Controller (where the OS says).
            .find(|d| d.usage_page() == 0 || (d.usage_page() == 0x01 && d.usage() == 0x08))
            .map(|d| (d.open_device(&api), d.product_string().unwrap_or("3D mouse").to_string()));
        if let Some((Ok(dev), name)) = found {
            if let Ok(mut c) = shared.connected.lock() {
                *c = Some(name);
            }
            let mut buf = [0u8; 64];
            let mut last_wake = Instant::now() - Duration::from_secs(1);
            loop {
                match dev.read_timeout(&mut buf, 500) {
                    Ok(0) => continue,
                    Ok(n) => {
                        if let Some(report) = parse_report(&buf[..n]) {
                            if let Ok(mut m) = shared.motion.lock() {
                                m.add(report);
                            }
                            // At most one wake per frame's worth of reports (they come at up to 125 a second).
                            if last_wake.elapsed() > Duration::from_millis(8) {
                                wake();
                                last_wake = Instant::now();
                            }
                        }
                    }
                    Err(_) => break, // unplugged
                }
            }
            if let Ok(mut c) = shared.connected.lock() {
                *c = None;
            }
        }
        std::thread::sleep(Duration::from_secs(3));
        let _ = api.refresh_devices();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reports_from_old_and_new_devices() {
        // Older: translation and rotation as two reports.
        let t = [1u8, 10, 0, 0xf6, 0xff, 100, 0];
        let r = [2u8, 0, 0, 50, 0, 0x9c, 0xff];
        assert_eq!(parse_report(&t), Some([Some([10, -10, 100]), None]));
        assert_eq!(parse_report(&r), Some([None, Some([0, 50, -100])]));
        let mut m = Motion::default();
        m.add(parse_report(&t).unwrap());
        m.add(parse_report(&r).unwrap());
        assert_eq!((m.t_reports, m.r_reports), (1, 1));
        // Three rotation reports to one translation report: each averages over its own.
        let mut m = Motion::default();
        m.add([Some([100, 0, 0]), None]);
        for _ in 0..3 {
            m.add([None, Some([200, 0, 0])]);
        }
        let (t, r) = m.average().unwrap();
        assert_eq!((t[0], r[0]), (100.0 - DEAD_ZONE, 200.0 - DEAD_ZONE));
        // Newer: all six axes in one report.
        let both = [1u8, 1, 0, 2, 0, 3, 0, 4, 0, 5, 0, 6, 0];
        assert_eq!(parse_report(&both), Some([Some([1, 2, 3]), Some([4, 5, 6])]));
        // Buttons aren't motion.
        assert_eq!(parse_report(&[3u8, 1, 0]), None);
    }

    #[test]
    fn the_dead_zone_keeps_a_resting_cap_still() {
        let mut m = Motion::default();
        m.add([Some([5, -8, 3]), Some([2, 0, -11])]);
        assert_eq!(m.average(), None);
        let mut m = Motion::default();
        m.add([Some([212, 0, 0]), Some([0, 0, 0])]);
        m.add([Some([188, 0, 0]), Some([0, 0, 0])]);
        let (t, r) = m.average().unwrap();
        assert_eq!(t, [200.0 - DEAD_ZONE, 0.0, 0.0]);
        assert_eq!(r, [0.0; 3]);
    }

    #[test]
    fn only_3d_mice_are_opened() {
        assert!(is_3d_mouse(0x256f, 0xc635)); // SpaceMouse Compact
        assert!(is_3d_mouse(0x046d, 0xc626)); // SpaceNavigator
        assert!(is_3d_mouse(0x046d, 0xc62e) && is_3d_mouse(0x046d, 0xc62f)); // SpaceMouse Wireless, cable and receiver
        assert!(!is_3d_mouse(0x046d, 0xc52b)); // a Logitech receiver
        assert!(!is_3d_mouse(0x045e, 0x0001));
    }
}
