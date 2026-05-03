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
