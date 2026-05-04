pub mod geometry;
pub mod index;
pub mod machine;
pub mod parser;
pub mod report;

use parser::ParseError;

#[derive(Debug, Clone, PartialEq)]
pub struct OverlapError {
    pub first_line: u32,
    pub first_source: String,
    pub second_line: u32,
    pub second_source: String,
    /// Length in mm of the shared collinear range (or arc length for arcs).
    pub overlap_length: f64,
}

#[derive(Debug)]
pub enum ValidatorError {
    Io(std::io::Error),
    Parse(ParseError),
}

impl From<std::io::Error> for ValidatorError {
    fn from(e: std::io::Error) -> Self {
        ValidatorError::Io(e)
    }
}

impl From<ParseError> for ValidatorError {
    fn from(e: ParseError) -> Self {
        ValidatorError::Parse(e)
    }
}

/// Default minimum overlap length when the slicer doesn't declare a nozzle diameter.
/// Overlaps shorter than this in the toolpath are treated as slicer micro-corrections.
pub const DEFAULT_NOZZLE_DIAMETER: f64 = 0.4;

/// Scan the file for an OrcaSlicer-style `; nozzle_diameter = <value>` comment.
/// Returns the parsed value if found, or `DEFAULT_NOZZLE_DIAMETER` otherwise.
pub fn parse_nozzle_diameter(input: &str) -> f64 {
    for raw in input.lines() {
        let line = raw.trim_start();
        let Some(after_semi) = line.strip_prefix(';') else {
            continue;
        };
        let Some(eq_idx) = after_semi.find('=') else {
            continue;
        };
        let key = after_semi[..eq_idx].trim();
        if !key.eq_ignore_ascii_case("nozzle_diameter") {
            continue;
        }
        // The value may contain comma-separated diameters (one per extruder).
        // Use the first one.
        let raw_val = after_semi[eq_idx + 1..]
            .split([',', ';'])
            .next()
            .unwrap_or("")
            .trim();
        if let Ok(v) = raw_val.parse::<f64>() {
            if v > 0.0 {
                return v;
            }
        }
    }
    DEFAULT_NOZZLE_DIAMETER
}

pub fn validate(input: &str) -> Result<Vec<OverlapError>, ValidatorError> {
    let min_overlap = parse_nozzle_diameter(input);
    let parsed = parser::parse_lines(input)?;
    let moves = machine::walk(&parsed);
    let pairs = index::find_overlaps(&moves, min_overlap);

    let mut errors: Vec<OverlapError> = pairs
        .into_iter()
        .map(|(i, j, length)| OverlapError {
            first_line: moves[i].line_num,
            first_source: moves[i].source.clone(),
            second_line: moves[j].line_num,
            second_source: moves[j].source.clone(),
            overlap_length: length,
        })
        .collect();

    errors.sort_by_key(|e| (e.second_line, e.first_line));
    Ok(errors)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validate_emits_one_error_for_two_identical_extrusions() {
        // G90 -> absolute mode
        // G1 Z0 -> move to Z0
        // G1 X10 Y0 E0.5 -> move from (0,0) to (10,0) with E=0.5, produces extrusion at line 3
        // G92 X0 Y0 E0 -> reset to (0,0) and E=0
        // G1 X10 Y0 E0.5 -> move from (0,0) to (10,0) with E=0.5, produces extrusion at line 5
        let input = "G90\nG1 Z0\nG1 X10 Y0 E0.5\nG92 X0 Y0 E0\nG1 X10 Y0 E0.5\n";
        let errors = validate(input).unwrap();
        assert_eq!(errors.len(), 1);
        assert_eq!(errors[0].first_line, 3);
        assert_eq!(errors[0].second_line, 5);
    }

    #[test]
    fn validate_returns_empty_for_non_overlapping_file() {
        let input = "G90\nG1 X10 Y0 E0.1\nG1 X20 Y0 E0.1\n";
        let errors = validate(input).unwrap();
        assert!(errors.is_empty());
    }

    #[test]
    fn validate_propagates_parse_error() {
        let input = "G90\nG1 X1.2.3\n";
        match validate(input) {
            Err(ValidatorError::Parse(e)) => assert_eq!(e.line_num, 2),
            other => panic!("expected parse error, got {:?}", other),
        }
    }

    #[test]
    fn parses_nozzle_diameter_from_orca_comment() {
        let input = "; nozzle_diameter = 0.6\nG90\n";
        assert_eq!(parse_nozzle_diameter(input), 0.6);
    }

    #[test]
    fn parses_nozzle_diameter_with_irregular_spacing() {
        let input = ";nozzle_diameter=0.25\n";
        assert_eq!(parse_nozzle_diameter(input), 0.25);
    }

    #[test]
    fn parses_first_nozzle_diameter_when_multi_extruder() {
        // OrcaSlicer multi-extruder format: comma-separated values
        let input = "; nozzle_diameter = 0.4,0.6\n";
        assert_eq!(parse_nozzle_diameter(input), 0.4);
    }

    #[test]
    fn defaults_to_0_4_when_nozzle_diameter_missing() {
        let input = "G90\nG1 X10 Y0 E0.1\n";
        assert_eq!(parse_nozzle_diameter(input), DEFAULT_NOZZLE_DIAMETER);
    }

    #[test]
    fn validate_short_overlap_below_nozzle_diameter_is_ignored() {
        // Two collinear extrusions sharing only 0.05mm — below default 0.4mm threshold.
        let input = "\
G90
G1 X1 Y0 E0.5
G92 X0.95 Y0 E0
G1 X2 Y0 E0.5
";
        let errors = validate(input).unwrap();
        assert!(errors.is_empty(),
            "expected no errors (overlap below 0.4mm); got {:?}", errors);
    }

    #[test]
    fn validate_orders_errors_by_second_then_first_line() {
        // Three identical extrusions at z=0 produce three pairs
        // Pairs (in insertion order): (idx 0, idx 1), (idx 0, idx 2), (idx 1, idx 2)
        // Lines: idx 0 -> line 3, idx 1 -> line 5, idx 2 -> line 7
        // Pairs by (second_line, first_line): (5, 3), (7, 3), (7, 5)
        let input = "\
G90
G1 Z0
G1 X10 Y0 E0.1
G92 X0 Y0 E0
G1 X10 Y0 E0.1
G92 X0 Y0 E0
G1 X10 Y0 E0.1
";
        let errors = validate(input).unwrap();
        assert_eq!(errors.len(), 3);
        assert_eq!((errors[0].first_line, errors[0].second_line), (3, 5));
        assert_eq!((errors[1].first_line, errors[1].second_line), (3, 7));
        assert_eq!((errors[2].first_line, errors[2].second_line), (5, 7));
    }
}
