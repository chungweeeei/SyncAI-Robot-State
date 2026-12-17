//! What the other robots get of this one's state: `FleetRobotState` on `fleet/robot_state`,
//! which syncai_dds_bridge sends to the fleet. Pure but for reading the map's `poses.txt`.

use std::fs;
use std::path::PathBuf;
use std::time::SystemTime;

/// Which mapping run a map is: FNV-1a 64 of its `poses.txt` as 16 hex digits, `""` for an empty
/// file. Octo3D's `mapFrameId()` (syncai_global_planner) computes the same, and a robot whose
/// value differs from the receiver's is ignored there: change both or neither.
#[must_use]
pub fn map_frame_id(poses: &[u8]) -> String {
    if poses.is_empty() {
        return String::new();
    }
    let hash = poses.iter().fold(0xcbf2_9ce4_8422_2325_u64, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    });
    format!("{hash:016x}")
}

/// The map frame of the map named last, re-read only when the name or the file changes.
#[derive(Default)]
pub struct MapFrame {
    name: String,
    stamp: Option<(u64, SystemTime)>,
    id: String,
}

impl MapFrame {
    /// `map/<name>/poses.txt`, relative: the node runs with the workspace root as its cwd, as
    /// every launch in the stack does. A missing file is the frame `""`.
    pub fn refresh(&mut self, name: &str) {
        let path = PathBuf::from("map").join(name).join("poses.txt");
        let stamp = fs::metadata(&path)
            .ok()
            .and_then(|m| Some((m.len(), m.modified().ok()?)));
        if name != self.name || stamp != self.stamp {
            self.id = if name.is_empty() {
                String::new()
            } else {
                fs::read(&path).map_or_else(|_| String::new(), |b| map_frame_id(&b))
            };
            self.name = name.to_owned();
            self.stamp = stamp;
        }
    }

    /// The frame [`Self::refresh`] found last.
    pub fn id(&self) -> &str {
        &self.id
    }
}

/// The `footprint` parameter, the costmaps' form: `"[[x, y], ...]"` in base_link, at least three
/// corners. `""` is no footprint.
pub fn parse_footprint(text: &str) -> Result<Vec<[f64; 2]>, String> {
    if text.trim().is_empty() {
        return Ok(Vec::new());
    }
    let corners: Vec<[f64; 2]> = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if corners.len() < 3 {
        return Err(format!("{} corners, at least 3 needed", corners.len()));
    }
    if corners
        .iter()
        .flatten()
        .any(|v| !v.is_finite() || v.abs() > 2.0)
    {
        return Err("a corner is not within 2 m of base_link".to_owned());
    }
    Ok(corners)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Octo3D's `test_peer_intent` hashes the same bytes; the value is FNV-1a 64's.
    #[test]
    fn a_map_frame_is_fnv1a_of_poses_txt() {
        assert_eq!(map_frame_id(b""), "");
        assert_eq!(map_frame_id(b"a"), "af63dc4c8601ec8c");
        assert_eq!(map_frame_id(b"0 0 0\n1 0 0\n").len(), 16);
        assert_ne!(
            map_frame_id(b"0 0 0\n1 0 0\n"),
            map_frame_id(b"0 0 0\n1 0 0.1\n")
        );
    }

    #[test]
    fn a_footprint_is_the_costmaps_form() {
        assert_eq!(
            parse_footprint("[[0.35,0.22],[0.35,-0.22],[-0.35,-0.22],[-0.35,0.22]]").unwrap()[2],
            [-0.35, -0.22]
        );
        assert!(parse_footprint("").unwrap().is_empty());
        assert!(parse_footprint("[[0.3,0.2],[0.3,-0.2]]").is_err());
        assert!(parse_footprint("[[0.3,0.2],[0.3,-0.2],[-9,0]]").is_err());
        assert!(parse_footprint("not json").is_err());
    }
}
