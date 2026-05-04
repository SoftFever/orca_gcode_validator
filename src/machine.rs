use crate::geometry::{ExtrudingMove, Path, TOL};
use crate::parser::{Command, ParsedLine};

pub struct MachineState {
    pos: [f64; 3],
    e: f64,
    xyz_absolute: bool,
    e_absolute: bool,
    e_mode_explicit: bool,
}

impl MachineState {
    pub fn new() -> Self {
        Self {
            pos: [0.0, 0.0, 0.0],
            e: 0.0,
            xyz_absolute: true,
            e_absolute: true,
            e_mode_explicit: false,
        }
    }
}

impl Default for MachineState {
    fn default() -> Self {
        Self::new()
    }
}

pub fn walk(lines: &[ParsedLine]) -> Vec<ExtrudingMove> {
    let mut state = MachineState::new();
    let mut out = Vec::new();
    for line in lines {
        if let Some(m) = step(&mut state, line) {
            out.push(m);
        }
    }
    out
}

fn step(state: &mut MachineState, line: &ParsedLine) -> Option<ExtrudingMove> {
    match &line.command {
        Command::G0 { x, y, z, e, .. } | Command::G1 { x, y, z, e, .. } => {
            apply_linear(state, *x, *y, *z, *e, line)
        }
        Command::G2 { x, y, i, j, e } => {
            apply_arc(state, *x, *y, *i, *j, *e, false, line)
        }
        Command::G3 { x, y, i, j, e } => {
            apply_arc(state, *x, *y, *i, *j, *e, true, line)
        }
        Command::G90 => {
            state.xyz_absolute = true;
            if !state.e_mode_explicit {
                state.e_absolute = true;
            }
            None
        }
        Command::G91 => {
            state.xyz_absolute = false;
            if !state.e_mode_explicit {
                state.e_absolute = false;
            }
            None
        }
        Command::G92 { x, y, z, e } => {
            if let Some(v) = x { state.pos[0] = *v; }
            if let Some(v) = y { state.pos[1] = *v; }
            if let Some(v) = z { state.pos[2] = *v; }
            if let Some(v) = e { state.e = *v; }
            None
        }
        Command::M82 => {
            state.e_absolute = true;
            state.e_mode_explicit = true;
            None
        }
        Command::M83 => {
            state.e_absolute = false;
            state.e_mode_explicit = true;
            None
        }
        Command::Other => None,
    }
}

fn apply_axis(current: f64, val: Option<f64>, absolute: bool) -> f64 {
    match val {
        Some(v) if absolute => v,
        Some(v) => current + v,
        None => current,
    }
}

fn apply_linear(
    state: &mut MachineState,
    x: Option<f64>, y: Option<f64>, z: Option<f64>, e: Option<f64>,
    line: &ParsedLine,
) -> Option<ExtrudingMove> {
    let start_xy = [state.pos[0], state.pos[1]];
    let new_x = apply_axis(state.pos[0], x, state.xyz_absolute);
    let new_y = apply_axis(state.pos[1], y, state.xyz_absolute);
    let new_z = apply_axis(state.pos[2], z, state.xyz_absolute);
    let new_e = apply_axis(state.e, e, state.e_absolute);
    let de = new_e - state.e;

    state.pos = [new_x, new_y, new_z];
    state.e = new_e;

    let dx = new_x - start_xy[0];
    let dy = new_y - start_xy[1];
    if (dx * dx + dy * dy).sqrt() < TOL {
        return None;
    }
    if de <= 0.0 {
        return None;
    }

    Some(ExtrudingMove {
        line_num: line.line_num,
        source: line.source.clone(),
        z: new_z,
        path: Path::Segment {
            a: start_xy,
            b: [new_x, new_y],
        },
    })
}

fn apply_arc(
    state: &mut MachineState,
    x: Option<f64>, y: Option<f64>, i: Option<f64>, j: Option<f64>, e: Option<f64>,
    ccw: bool,
    line: &ParsedLine,
) -> Option<ExtrudingMove> {
    let start_xy = [state.pos[0], state.pos[1]];
    let new_x = apply_axis(state.pos[0], x, state.xyz_absolute);
    let new_y = apply_axis(state.pos[1], y, state.xyz_absolute);
    let new_e = apply_axis(state.e, e, state.e_absolute);
    let de = new_e - state.e;

    let cx = start_xy[0] + i.unwrap_or(0.0);
    let cy = start_xy[1] + j.unwrap_or(0.0);
    let radius = ((start_xy[0] - cx).powi(2) + (start_xy[1] - cy).powi(2)).sqrt();
    let start_angle = (start_xy[1] - cy).atan2(start_xy[0] - cx);
    let end_angle = (new_y - cy).atan2(new_x - cx);

    state.pos[0] = new_x;
    state.pos[1] = new_y;
    state.e = new_e;

    if de <= 0.0 || radius < TOL {
        return None;
    }

    Some(ExtrudingMove {
        line_num: line.line_num,
        source: line.source.clone(),
        z: state.pos[2],
        path: Path::Arc {
            center: [cx, cy],
            radius,
            start_angle,
            end_angle,
            ccw,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(line_num: u32, command: Command) -> ParsedLine {
        ParsedLine {
            line_num,
            source: format!("<line {}>", line_num),
            command,
        }
    }

    fn segment(m: &ExtrudingMove) -> ([f64; 2], [f64; 2]) {
        match m.path {
            Path::Segment { a, b } => (a, b),
            Path::Arc { .. } => panic!("expected segment, got arc"),
        }
    }

    #[test]
    fn absolute_mode_extruding_g1_emits_segment() {
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G1 {
                x: Some(10.0), y: Some(0.0), z: None, e: Some(0.1), f: None,
            }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1);
        assert_eq!(moves[0].line_num, 2);
        assert_eq!(moves[0].z, 0.0);
        assert_eq!(segment(&moves[0]), ([0.0, 0.0], [10.0, 0.0]));
    }

    #[test]
    fn pure_z_move_emits_no_segment() {
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G1 {
                x: None, y: None, z: Some(0.2), e: Some(0.5), f: None,
            }),
        ];
        assert!(walk(&lines).is_empty());
    }

    #[test]
    fn retraction_emits_no_segment() {
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G1 {
                x: None, y: None, z: None, e: Some(-2.0), f: None,
            }),
        ];
        assert!(walk(&lines).is_empty());
    }

    #[test]
    fn non_extruding_g1_emits_no_segment() {
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G1 {
                x: Some(10.0), y: Some(10.0), z: None, e: None, f: None,
            }),
        ];
        assert!(walk(&lines).is_empty());
    }

    #[test]
    fn relative_mode_g1_uses_offsets() {
        // Start at (0,0). G92 to (5,5). G91. G1 X10 Y0 E0.1 -> (15,5)
        let lines = vec![
            line(1, Command::G92 { x: Some(5.0), y: Some(5.0), z: None, e: None }),
            line(2, Command::G91),
            line(3, Command::G1 {
                x: Some(10.0), y: Some(0.0), z: None, e: Some(0.1), f: None,
            }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1);
        assert_eq!(segment(&moves[0]), ([5.0, 5.0], [15.0, 5.0]));
    }

    #[test]
    fn g92_resets_position_without_emitting_segment() {
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G92 { x: Some(50.0), y: Some(50.0), z: None, e: None }),
            // Subsequent extrusion should start from (50, 50)
            line(3, Command::G1 {
                x: Some(60.0), y: Some(50.0), z: None, e: Some(0.1), f: None,
            }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1);
        assert_eq!(segment(&moves[0]), ([50.0, 50.0], [60.0, 50.0]));
    }

    #[test]
    fn m83_makes_e_relative_independent_of_xyz_mode() {
        // G90 (xyz absolute), M83 (e relative)
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::M83),
            // Each E5 move adds 5 to E
            line(3, Command::G1 { x: Some(10.0), y: Some(0.0), z: None, e: Some(5.0), f: None }),
            line(4, Command::G1 { x: Some(10.0), y: Some(10.0), z: None, e: Some(5.0), f: None }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 2);
        // Both moves should be extruding (positive de each time)
        assert_eq!(segment(&moves[0]), ([0.0, 0.0], [10.0, 0.0]));
        assert_eq!(segment(&moves[1]), ([10.0, 0.0], [10.0, 10.0]));
    }

    #[test]
    fn explicit_m83_survives_later_g90() {
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::M83),
            line(3, Command::G1 { x: Some(10.0), y: Some(0.0), z: None, e: Some(5.0), f: None }),
            line(4, Command::G90),
            line(5, Command::G1 { x: Some(20.0), y: Some(0.0), z: None, e: Some(5.0), f: None }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 2);
        assert_eq!(segment(&moves[0]), ([0.0, 0.0], [10.0, 0.0]));
        assert_eq!(segment(&moves[1]), ([10.0, 0.0], [20.0, 0.0]));
    }

    #[test]
    fn explicit_m82_survives_later_g91() {
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::M82),
            line(3, Command::G1 { x: Some(10.0), y: Some(0.0), z: None, e: Some(5.0), f: None }),
            line(4, Command::G91),
            line(5, Command::G1 { x: Some(10.0), y: Some(0.0), z: None, e: Some(5.0), f: None }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1);
        assert_eq!(segment(&moves[0]), ([0.0, 0.0], [10.0, 0.0]));
    }

    #[test]
    fn m82_after_g91_keeps_xyz_relative_and_e_absolute() {
        // G91 flips both XYZ and E to relative; M82 then flips E (only) back to absolute.
        // Result: XYZ relative, E absolute.
        let lines = vec![
            line(1, Command::G91),
            line(2, Command::M82),
            // From (0,0,0,e=0). XY relative, E absolute.
            // G1 X10 E5 -> moves to (10,0), e becomes absolute 5, de = 5 -> emit segment
            line(3, Command::G1 { x: Some(10.0), y: Some(0.0), z: None, e: Some(5.0), f: None }),
            // G1 X10 E5 -> XY relative so moves to (20,0); e set absolute to 5, de = 0 -> no emit
            line(4, Command::G1 { x: Some(10.0), y: Some(0.0), z: None, e: Some(5.0), f: None }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1, "expected 1 segment from line 3 only");
        assert_eq!(segment(&moves[0]), ([0.0, 0.0], [10.0, 0.0]));
    }

    #[test]
    fn three_d_diagonal_emits_segment_at_ending_z() {
        // G1 with X+Y+Z change while extruding. Spec: project to XY at ending Z.
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G1 {
                x: Some(10.0), y: Some(10.0), z: Some(0.5), e: Some(0.1), f: None,
            }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1);
        assert_eq!(moves[0].z, 0.5);
        assert_eq!(segment(&moves[0]), ([0.0, 0.0], [10.0, 10.0]));
    }

    #[test]
    fn zero_length_xy_move_with_extrusion_skipped() {
        // Already at (10,10), G1 X10 Y10 E0.5 — zero XY change.
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G1 { x: Some(10.0), y: Some(10.0), z: None, e: Some(0.5), f: None }),
            // Now at (10,10). Issuing the same command again is zero-length.
            line(3, Command::G1 { x: Some(10.0), y: Some(10.0), z: None, e: Some(0.5), f: None }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1);
        assert_eq!(moves[0].line_num, 2);
    }

    #[test]
    fn g2_arc_emits_arc_path() {
        // Quarter arc CW from (1,0) to (0,1) around origin, with extrusion
        let lines = vec![
            line(1, Command::G90),
            line(2, Command::G92 { x: Some(1.0), y: Some(0.0), z: None, e: None }),
            line(3, Command::G2 {
                x: Some(0.0), y: Some(1.0),
                i: Some(-1.0), j: Some(0.0),  // center offset from (1,0) -> (0,0)
                e: Some(0.1),
            }),
        ];
        let moves = walk(&lines);
        assert_eq!(moves.len(), 1);
        match moves[0].path {
            Path::Arc { center, radius, ccw, .. } => {
                assert!((center[0]).abs() < 1e-9);
                assert!((center[1]).abs() < 1e-9);
                assert!((radius - 1.0).abs() < 1e-9);
                assert!(!ccw); // G2 = clockwise
            }
            _ => panic!("expected arc"),
        }
    }
}
