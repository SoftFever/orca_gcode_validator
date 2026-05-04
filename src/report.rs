use crate::OverlapError;

pub fn format_errors(errors: &[OverlapError]) -> String {
    use std::fmt::Write;
    let mut s = String::new();
    for err in errors {
        writeln!(
            s,
            "Error: line {} overlaps with line {} (overlap {:.3}mm)",
            err.second_line, err.first_line, err.overlap_length
        )
        .unwrap();
        writeln!(s, "  line {}: {}", err.first_line, err.first_source).unwrap();
        writeln!(s, "  line {}: {}", err.second_line, err.second_source).unwrap();
        writeln!(s).unwrap();
    }
    writeln!(s, "{} error(s) found.", errors.len()).unwrap();
    s
}

pub fn pass_message() -> &'static str {
    "Pass"
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_two_errors_in_expected_layout() {
        let errors = vec![
            OverlapError {
                first_line: 26,
                first_source: "G1 X10 Y10 E0.5".to_string(),
                second_line: 27,
                second_source: "G1 X10 Y10 E0.5".to_string(),
                overlap_length: 14.142,
            },
            OverlapError {
                first_line: 49,
                first_source: "G1 X20 Y20 E0.3".to_string(),
                second_line: 51,
                second_source: "G1 X20 Y20 E0.3".to_string(),
                overlap_length: 28.284,
            },
        ];
        let s = format_errors(&errors);
        let expected = "\
Error: line 27 overlaps with line 26 (overlap 14.142mm)
  line 26: G1 X10 Y10 E0.5
  line 27: G1 X10 Y10 E0.5

Error: line 51 overlaps with line 49 (overlap 28.284mm)
  line 49: G1 X20 Y20 E0.3
  line 51: G1 X20 Y20 E0.3

2 error(s) found.
";
        assert_eq!(s, expected);
    }

    #[test]
    fn formats_single_error() {
        let errors = vec![OverlapError {
            first_line: 4,
            first_source: "G1 X10 Y10 E0.5".to_string(),
            second_line: 6,
            second_source: "G1 X10 Y10 E0.5".to_string(),
            overlap_length: 10.0,
        }];
        let s = format_errors(&errors);
        let expected = "\
Error: line 6 overlaps with line 4 (overlap 10.000mm)
  line 4: G1 X10 Y10 E0.5
  line 6: G1 X10 Y10 E0.5

1 error(s) found.
";
        assert_eq!(s, expected);
    }

    #[test]
    fn pass_message_is_pass() {
        assert_eq!(pass_message(), "Pass");
    }
}
