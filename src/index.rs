use rstar::{RTree, RTreeObject, AABB};

use crate::geometry::{arc_overlap_length, segment_overlap_length, ExtrudingMove, Path, TOL};

#[derive(Debug, Clone)]
struct IndexedMove {
    idx: usize,
    min: [f64; 3],
    max: [f64; 3],
}

impl RTreeObject for IndexedMove {
    type Envelope = AABB<[f64; 3]>;
    fn envelope(&self) -> Self::Envelope {
        AABB::from_corners(self.min, self.max)
    }
}

fn move_aabb(m: &ExtrudingMove, tol: f64) -> ([f64; 3], [f64; 3]) {
    let (xmin, xmax, ymin, ymax) = match &m.path {
        Path::Segment { a, b } => (
            a[0].min(b[0]),
            a[0].max(b[0]),
            a[1].min(b[1]),
            a[1].max(b[1]),
        ),
        Path::Arc { center, radius, .. } => (
            center[0] - radius,
            center[0] + radius,
            center[1] - radius,
            center[1] + radius,
        ),
    };
    (
        [xmin - tol, ymin - tol, m.z - tol],
        [xmax + tol, ymax + tol, m.z + tol],
    )
}

fn path_overlap_length(a: &Path, b: &Path) -> Option<f64> {
    match (a, b) {
        (Path::Segment { a: a0, b: a1 }, Path::Segment { a: b0, b: b1 }) => {
            segment_overlap_length((*a0, *a1), (*b0, *b1), TOL)
        }
        (
            Path::Arc { center: ac, radius: ar, start_angle: as_, end_angle: ae, ccw: acw },
            Path::Arc { center: bc, radius: br, start_angle: bs, end_angle: be, ccw: bcw },
        ) => arc_overlap_length(*ac, *ar, *as_, *ae, *acw, *bc, *br, *bs, *be, *bcw, TOL),
        _ => None, // segment-arc never has non-zero collinear overlap
    }
}

/// Finds overlapping move pairs. Each tuple is `(lower_idx, higher_idx, overlap_length_mm)`.
/// Pairs whose overlap length is `<= min_overlap` are filtered out.
pub fn find_overlaps(moves: &[ExtrudingMove], min_overlap: f64) -> Vec<(usize, usize, f64)> {
    let mut tree: RTree<IndexedMove> = RTree::new();
    let mut overlaps: Vec<(usize, usize, f64)> = Vec::new();

    for (idx, m) in moves.iter().enumerate() {
        let (min, max) = move_aabb(m, TOL);
        let envelope = AABB::from_corners(min, max);

        for candidate in tree.locate_in_envelope_intersecting(&envelope) {
            let other_idx = candidate.idx;
            let other = &moves[other_idx];
            if (m.z - other.z).abs() > TOL {
                continue;
            }
            if let Some(len) = path_overlap_length(&m.path, &other.path) {
                if len > min_overlap {
                    let lo = other_idx.min(idx);
                    let hi = other_idx.max(idx);
                    overlaps.push((lo, hi, len));
                }
            }
        }

        tree.insert(IndexedMove { idx, min, max });
    }

    overlaps
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seg_move(line_num: u32, z: f64, a: [f64; 2], b: [f64; 2]) -> ExtrudingMove {
        ExtrudingMove {
            line_num,
            source: format!("<{}>", line_num),
            z,
            path: Path::Segment { a, b },
        }
    }

    fn pair_indices(pairs: &[(usize, usize, f64)]) -> Vec<(usize, usize)> {
        pairs.iter().map(|&(a, b, _)| (a, b)).collect()
    }

    #[test]
    fn detects_identical_pair() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [0.0, 0.0], [10.0, 0.0]),
        ];
        let pairs = find_overlaps(&moves, TOL);
        assert_eq!(pair_indices(&pairs), vec![(0, 1)]);
        assert!((pairs[0].2 - 10.0).abs() < TOL, "expected ~10mm overlap, got {}", pairs[0].2);
    }

    #[test]
    fn ignores_pairs_at_different_z() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.2, [0.0, 0.0], [10.0, 0.0]), // identical XY, different Z
        ];
        assert!(find_overlaps(&moves, TOL).is_empty());
    }

    #[test]
    fn ignores_endpoint_meeting_pair() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [10.0, 0.0], [20.0, 0.0]),
        ];
        assert!(find_overlaps(&moves, TOL).is_empty());
    }

    #[test]
    fn detects_partial_collinear_overlap() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [5.0, 0.0], [15.0, 0.0]),
        ];
        let pairs = find_overlaps(&moves, TOL);
        assert_eq!(pair_indices(&pairs), vec![(0, 1)]);
        assert!((pairs[0].2 - 5.0).abs() < TOL, "expected ~5mm overlap, got {}", pairs[0].2);
    }

    #[test]
    fn pair_indices_are_sorted_low_high() {
        let moves = vec![
            seg_move(1, 0.0, [100.0, 100.0], [110.0, 100.0]), // far away — no overlap
            seg_move(2, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(3, 0.0, [0.0, 0.0], [10.0, 0.0]),         // overlaps move 2 (idx 1)
        ];
        let pairs = find_overlaps(&moves, TOL);
        assert_eq!(pair_indices(&pairs), vec![(1, 2)]);
    }

    #[test]
    fn three_overlapping_moves_emit_three_pairs() {
        // Each pair is reported once when the second of the pair is inserted.
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(3, 0.0, [0.0, 0.0], [10.0, 0.0]),
        ];
        let mut pairs = find_overlaps(&moves, TOL);
        pairs.sort_by_key(|&(a, b, _)| (a, b));
        assert_eq!(pair_indices(&pairs), vec![(0, 1), (0, 2), (1, 2)]);
    }

    #[test]
    fn min_overlap_filter_drops_short_overlaps() {
        // Two collinear segments sharing only 0.05mm — below 0.4mm threshold.
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [1.0, 0.0]),
            seg_move(2, 0.0, [0.95, 0.0], [2.0, 0.0]),
        ];
        assert!(find_overlaps(&moves, 0.4).is_empty());
    }

    #[test]
    fn min_overlap_filter_keeps_long_overlaps() {
        // Two collinear segments sharing 0.5mm — above 0.4mm threshold.
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [1.0, 0.0]),
            seg_move(2, 0.0, [0.5, 0.0], [2.0, 0.0]),
        ];
        let pairs = find_overlaps(&moves, 0.4);
        assert_eq!(pair_indices(&pairs), vec![(0, 1)]);
        assert!((pairs[0].2 - 0.5).abs() < TOL, "expected ~0.5mm overlap, got {}", pairs[0].2);
    }
}
