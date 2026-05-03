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

pub fn validate(input: &str) -> Result<Vec<OverlapError>, ValidatorError> {
    let parsed = parser::parse_lines(input)?;
    let moves = machine::walk(&parsed);
    let pairs = index::find_overlaps(&moves);

    let mut errors: Vec<OverlapError> = pairs
        .into_iter()
        .map(|(i, j)| OverlapError {
            first_line: moves[i].line_num,
            first_source: moves[i].source.clone(),
            second_line: moves[j].line_num,
            second_source: moves[j].source.clone(),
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
