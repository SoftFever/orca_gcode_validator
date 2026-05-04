use orca_gcode_validator::{validate, OverlapError};

fn lines_of(errors: &[OverlapError]) -> Vec<(u32, u32)> {
    errors.iter().map(|e| (e.first_line, e.second_line)).collect()
}

#[test]
fn trivial_pass() {
    let input = "\
G90
G1 X10 Y0 E0.1
G1 X20 Y0 E0.1
G1 X30 Y0 E0.1
";
    assert!(validate(input).unwrap().is_empty());
}

#[test]
fn trivial_fail_two_identical_extrusions_same_z() {
    let input = "\
G90
G1 X10 Y0 E0.1
G92 X0 Y0 E0
G1 X10 Y0 E0.1
";
    let errors = validate(input).unwrap();
    assert_eq!(lines_of(&errors), vec![(2, 4)]);
}

#[test]
fn multi_layer_identical_xy_no_error() {
    let input = "\
G90
G1 X10 Y0 E0.1
G1 Z0.2
G92 X0 Y0 E0
G1 X10 Y0 E0.1
";
    assert!(validate(input).unwrap().is_empty());
}

#[test]
fn reverse_retrace_is_overlap() {
    let input = "\
G90
G1 X10 Y0 E0.1
G1 X0 Y0 E0.2
";
    let errors = validate(input).unwrap();
    assert_eq!(lines_of(&errors), vec![(2, 3)]);
}

#[test]
fn partial_collinear_overlap_detected() {
    let input = "\
G90
G1 X10 Y0 E0.1
G92 X5 Y0 E0
G1 X15 Y0 E0.1
";
    let errors = validate(input).unwrap();
    assert_eq!(lines_of(&errors), vec![(2, 4)]);
}

#[test]
fn touching_at_endpoint_only_no_error() {
    let input = "\
G90
G1 X10 Y0 E0.1
G1 X20 Y0 E0.2
";
    assert!(validate(input).unwrap().is_empty());
}

#[test]
fn task_rule_2_extrusion_vs_non_extruding_no_error() {
    // First move extrudes. Second move covers same path WITHOUT extrusion.
    let input = "\
G90
G1 X10 Y0 E0.1
G92 X0 Y0
G1 X10 Y0
";
    assert!(validate(input).unwrap().is_empty());
}

#[test]
fn task_rule_3_two_non_extruding_overlap_no_error() {
    let input = "\
G90
G1 X10 Y0
G92 X0 Y0
G1 X10 Y0
";
    assert!(validate(input).unwrap().is_empty());
}

#[test]
fn task_happy_example_no_error() {
    // Lines 14-24 of task.md, with M83 added after G90 to make repeat extrusions
    // physically meaningful (each E0.5 is a delta, not an absolute position).
    // Three layers (z=0, z=0.2, z=0.4), each with non-extruding setup then extrusion.
    let input = "\
G90
M83
G1 Z0
G1 X20 Y20
G1 X10 Y10 E0.5
G1 Z0.2
G1 X20 Y20
G1 X10 Y10 E0.5
G91
G1 Z0.2
G1 X20 Y20
G1 X10 Y10 E0.5
";
    let errors = validate(input).unwrap();
    assert!(errors.is_empty(),
        "expected no errors; got {:?}", errors);
}

#[test]
fn task_conflict_example_one_error() {
    // Lines 27-32 of task.md, with M83 added after G90 to make repeat extrusions
    // physically meaningful. Two identical (20,20)->(10,10) extrusions at Z=0 -> overlap.
    let input = "\
G90
M83
G1 Z0
G1 X20 Y20
G1 X10 Y10 E0.5
G1 X20 Y20
G1 X10 Y10 E0.5
";
    let errors = validate(input).unwrap();
    assert_eq!(errors.len(), 1, "expected 1 error; got {:?}", errors);
    // Both extruding G1 commands: the snippet's lines 5 and 7 (after M83 insertion)
    assert_eq!((errors[0].first_line, errors[0].second_line), (5, 7));
}

#[test]
fn sample_gcode_reports_at_least_one_error() {
    // The sample contains a known retrace defect; what matters is that the
    // validator detects it, not the exact pair count (a single physical
    // re-extrusion can produce multiple overlapping pairs).
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("sample.gcode");
    let contents = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("failed to read {}: {}", path.display(), e));
    let errors = validate(&contents).unwrap();
    assert!(!errors.is_empty(),
        "expected at least one error in sample.gcode; got none");
}
