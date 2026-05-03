pub const TOL: f64 = 1e-3;

#[derive(Debug, Clone, PartialEq)]
pub enum Path {
    Segment {
        a: [f64; 2],
        b: [f64; 2],
    },
    Arc {
        center: [f64; 2],
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        ccw: bool,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct ExtrudingMove {
    pub line_num: u32,
    pub source: String,
    pub z: f64,
    pub path: Path,
}

pub fn arcs_overlap(
    a_center: [f64; 2], a_radius: f64, a_start: f64, a_end: f64, a_ccw: bool,
    b_center: [f64; 2], b_radius: f64, b_start: f64, b_end: f64, b_ccw: bool,
    tol: f64,
) -> bool {
    let dx = a_center[0] - b_center[0];
    let dy = a_center[1] - b_center[1];
    if (dx * dx + dy * dy).sqrt() > tol {
        return false;
    }
    if (a_radius - b_radius).abs() > tol {
        return false;
    }
    if a_radius < tol {
        return false;
    }

    let ang_tol = tol / a_radius;
    let intervals_a = arc_to_intervals(a_start, a_end, a_ccw);
    let intervals_b = arc_to_intervals(b_start, b_end, b_ccw);

    for &(a0, a1) in &intervals_a {
        for &(b0, b1) in &intervals_b {
            let lo = a0.max(b0);
            let hi = a1.min(b1);
            if hi - lo > ang_tol {
                return true;
            }
        }
    }
    false
}

/// Convert an arc (start, end, direction) to a list of CCW angle intervals on [0, 2π).
/// May return 1 or 2 intervals depending on whether the arc wraps past 0.
fn arc_to_intervals(start: f64, end: f64, ccw: bool) -> Vec<(f64, f64)> {
    let two_pi = std::f64::consts::TAU;
    let normalize = |a: f64| ((a % two_pi) + two_pi) % two_pi;
    let mut s = normalize(start);
    let mut e = normalize(end);
    if !ccw {
        std::mem::swap(&mut s, &mut e);
    }
    if (e - s).abs() < 1e-12 {
        // Degenerate (zero-sweep). Return an empty interval list — no overlap possible.
        return Vec::new();
    }
    if e > s {
        vec![(s, e)]
    } else {
        // Wraps past 0
        vec![(s, two_pi), (0.0, e)]
    }
}

pub fn segments_overlap(
    a: ([f64; 2], [f64; 2]),
    b: ([f64; 2], [f64; 2]),
    tol: f64,
) -> bool {
    let (a0, a1) = a;
    let (b0, b1) = b;

    // Length of segment a
    let dx = a1[0] - a0[0];
    let dy = a1[1] - a0[1];
    let len = (dx * dx + dy * dy).sqrt();
    if len < tol {
        return false; // degenerate a
    }
    let dir = [dx / len, dy / len];
    let normal = [-dir[1], dir[0]];

    // Perpendicular distance from b's endpoints to the infinite line through a
    let pd_b0 = (b0[0] - a0[0]) * normal[0] + (b0[1] - a0[1]) * normal[1];
    let pd_b1 = (b1[0] - a0[0]) * normal[0] + (b1[1] - a0[1]) * normal[1];
    if pd_b0.abs() > tol || pd_b1.abs() > tol {
        return false;
    }

    // Project both segments onto a's direction (a's start = origin)
    let pa0 = 0.0_f64;
    let pa1 = len;
    let pb0 = (b0[0] - a0[0]) * dir[0] + (b0[1] - a0[1]) * dir[1];
    let pb1 = (b1[0] - a0[0]) * dir[0] + (b1[1] - a0[1]) * dir[1];

    let (ta_lo, ta_hi) = (pa0.min(pa1), pa0.max(pa1));
    let (tb_lo, tb_hi) = (pb0.min(pb1), pb0.max(pb1));

    let lo = ta_lo.max(tb_lo);
    let hi = ta_hi.min(tb_hi);
    hi - lo > tol
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn arcs_on_same_circle_with_overlapping_angles_overlap() {
        // Both quarter-circle arcs CCW on unit circle at origin
        // Arc A covers 0 -> π/2 (first quadrant)
        // Arc B covers π/4 -> 3π/4 (overlaps A from π/4 to π/2)
        assert!(arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI / 2.0, true,
            [0.0, 0.0], 1.0, PI / 4.0, 3.0 * PI / 4.0, true,
            TOL,
        ));
    }

    #[test]
    fn arcs_on_same_circle_disjoint_angles_do_not_overlap() {
        // A: 0 -> π/2,  B: π -> 3π/2  — opposite sides
        assert!(!arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI / 2.0, true,
            [0.0, 0.0], 1.0, PI, 3.0 * PI / 2.0, true,
            TOL,
        ));
    }

    #[test]
    fn concentric_arcs_different_radii_do_not_overlap() {
        // Same center, different radius — different circle
        assert!(!arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI, true,
            [0.0, 0.0], 2.0, 0.0, PI, true,
            TOL,
        ));
    }

    #[test]
    fn arcs_on_different_centers_do_not_overlap() {
        assert!(!arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI, true,
            [5.0, 0.0], 1.0, 0.0, PI, true,
            TOL,
        ));
    }

    #[test]
    fn arc_overlapping_across_zero_wraparound() {
        // A: 350° -> 10° CCW (wraps past 0, covers 350-360 + 0-10)
        // B: 5° -> 15° CCW
        // Overlaps in 5° -> 10°
        let deg = PI / 180.0;
        assert!(arcs_overlap(
            [0.0, 0.0], 1.0, 350.0 * deg, 10.0 * deg, true,
            [0.0, 0.0], 1.0,   5.0 * deg, 15.0 * deg, true,
            TOL,
        ));
    }

    #[test]
    fn cw_and_ccw_arcs_covering_same_range_overlap() {
        // A: 0 -> π/2 CCW (covers first quadrant)
        // B: π/2 -> 0 CW (covers first quadrant in opposite direction)
        // They cover the same physical arc.
        assert!(arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI / 2.0, true,
            [0.0, 0.0], 1.0, PI / 2.0, 0.0, false,
            TOL,
        ));
    }

    #[test]
    fn identical_segments_overlap() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        assert!(segments_overlap(a, a, TOL));
    }

    #[test]
    fn reversed_segment_overlaps() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([10.0, 0.0], [0.0, 0.0]);
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn endpoint_meeting_only_does_not_overlap() {
        // Two segments sharing exactly one point — typical adjacent extrusion path
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([10.0, 0.0], [20.0, 0.0]);
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn parallel_segments_far_apart_do_not_overlap() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([0.0, 1.0], [10.0, 1.0]); // 1mm offset, well above TOL
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn parallel_segments_within_tol_overlap() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([0.0, 0.0005], [10.0, 0.0005]); // 0.5 micron offset, within 1mm TOL
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn collinear_partial_overlap_detected() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([5.0, 0.0], [15.0, 0.0]); // shares X=5..10
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn collinear_with_gap_does_not_overlap() {
        let a = ([0.0, 0.0], [5.0, 0.0]);
        let b = ([5.002, 0.0], [10.0, 0.0]); // 2 micron gap, > TOL
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn crossing_segments_do_not_overlap() {
        // Two segments forming an X — they cross at one point but aren't collinear
        let a = ([0.0, 0.0], [10.0, 10.0]);
        let b = ([0.0, 10.0], [10.0, 0.0]);
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn b_contained_in_a_overlaps() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([2.0, 0.0], [8.0, 0.0]);
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn diagonal_collinear_overlap() {
        let a = ([0.0, 0.0], [10.0, 10.0]);
        let b = ([5.0, 5.0], [15.0, 15.0]);
        assert!(segments_overlap(a, b, TOL));
    }
}
