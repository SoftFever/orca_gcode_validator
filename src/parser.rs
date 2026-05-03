use std::collections::HashMap;
use std::num::ParseFloatError;

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    G0  { x: Option<f64>, y: Option<f64>, z: Option<f64>, e: Option<f64>, f: Option<f64> },
    G1  { x: Option<f64>, y: Option<f64>, z: Option<f64>, e: Option<f64>, f: Option<f64> },
    G2  { x: Option<f64>, y: Option<f64>, i: Option<f64>, j: Option<f64>, e: Option<f64> },
    G3  { x: Option<f64>, y: Option<f64>, i: Option<f64>, j: Option<f64>, e: Option<f64> },
    G90,
    G91,
    G92 { x: Option<f64>, y: Option<f64>, z: Option<f64>, e: Option<f64> },
    M82,
    M83,
    Other,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParsedLine {
    pub line_num: u32,
    pub source: String,
    pub command: Command,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParseError {
    pub line_num: u32,
    pub message: String,
}

pub fn parse_lines(input: &str) -> Result<Vec<ParsedLine>, ParseError> {
    let mut out = Vec::new();
    for (idx, raw) in input.lines().enumerate() {
        let line_num = (idx + 1) as u32;
        if let Some(parsed) = parse_line(raw, line_num)? {
            out.push(parsed);
        }
    }
    Ok(out)
}

fn parse_line(raw: &str, line_num: u32) -> Result<Option<ParsedLine>, ParseError> {
    let source = raw.to_string();
    let payload = match raw.split_once(';') {
        Some((before, _)) => before,
        None => raw,
    };
    let trimmed = payload.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }

    let mut tokens = trimmed.split_whitespace();
    let head = tokens.next().unwrap().to_ascii_uppercase();

    // Only parse axis parameters for commands we know and care about.
    // Unknown commands (EXCLUDE_OBJECT_DEFINE, PRINT_START, etc.) may have
    // non-standard token formats (e.g. NAME=foo, CENTER=x,y) that are not
    // valid axis-letter + number pairs.
    let known = matches!(
        head.as_str(),
        "G0" | "G00" | "G1" | "G01" | "G2" | "G02" | "G3" | "G03"
        | "G90" | "G91" | "G92" | "M82" | "M83"
    );

    let command = if !known {
        Command::Other
    } else {
        let axes = parse_axes(tokens, line_num)?;
        match head.as_str() {
            "G0" | "G00" => Command::G0 {
                x: axes.get(&'X').copied(), y: axes.get(&'Y').copied(),
                z: axes.get(&'Z').copied(), e: axes.get(&'E').copied(),
                f: axes.get(&'F').copied(),
            },
            "G1" | "G01" => Command::G1 {
                x: axes.get(&'X').copied(), y: axes.get(&'Y').copied(),
                z: axes.get(&'Z').copied(), e: axes.get(&'E').copied(),
                f: axes.get(&'F').copied(),
            },
            "G2" | "G02" => Command::G2 {
                x: axes.get(&'X').copied(), y: axes.get(&'Y').copied(),
                i: axes.get(&'I').copied(), j: axes.get(&'J').copied(),
                e: axes.get(&'E').copied(),
            },
            "G3" | "G03" => Command::G3 {
                x: axes.get(&'X').copied(), y: axes.get(&'Y').copied(),
                i: axes.get(&'I').copied(), j: axes.get(&'J').copied(),
                e: axes.get(&'E').copied(),
            },
            "G90" => Command::G90,
            "G91" => Command::G91,
            "G92" => Command::G92 {
                x: axes.get(&'X').copied(), y: axes.get(&'Y').copied(),
                z: axes.get(&'Z').copied(), e: axes.get(&'E').copied(),
            },
            "M82" => Command::M82,
            "M83" => Command::M83,
            _ => Command::Other,
        }
    };

    Ok(Some(ParsedLine { line_num, source, command }))
}

fn parse_axes<'a, I: Iterator<Item = &'a str>>(
    tokens: I,
    line_num: u32,
) -> Result<HashMap<char, f64>, ParseError> {
    let mut map = HashMap::new();
    for tok in tokens {
        if tok.is_empty() {
            continue;
        }
        let mut chars = tok.chars();
        let letter = chars.next().unwrap().to_ascii_uppercase();
        let num_str: String = chars.collect();
        let value: f64 = num_str.parse().map_err(|e: ParseFloatError| ParseError {
            line_num,
            message: format!("malformed number in token '{}': {}", tok, e),
        })?;
        map.insert(letter, value);
    }
    Ok(map)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cmd(input: &str) -> Command {
        let parsed = parse_lines(input).unwrap();
        assert_eq!(parsed.len(), 1, "expected exactly 1 parsed line, got {}", parsed.len());
        parsed[0].command.clone()
    }

    #[test]
    fn parses_g1_with_all_axes() {
        let c = cmd("G1 X10 Y10 Z0.2 E0.5 F1200");
        assert_eq!(c, Command::G1 {
            x: Some(10.0), y: Some(10.0), z: Some(0.2), e: Some(0.5), f: Some(1200.0),
        });
    }

    #[test]
    fn parses_g1_with_partial_axes() {
        assert_eq!(cmd("G1 X10"), Command::G1 {
            x: Some(10.0), y: None, z: None, e: None, f: None,
        });
    }

    #[test]
    fn parses_lowercase() {
        assert_eq!(cmd("g1 x10 y10 e0.5"), Command::G1 {
            x: Some(10.0), y: Some(10.0), z: None, e: Some(0.5), f: None,
        });
    }

    #[test]
    fn parses_negative_and_decimal_only_numbers() {
        assert_eq!(cmd("G1 X-1.5 Y.5 E-0.2"), Command::G1 {
            x: Some(-1.5), y: Some(0.5), z: None, e: Some(-0.2), f: None,
        });
    }

    #[test]
    fn strips_inline_comments() {
        assert_eq!(cmd("G1 X10 ; this is a comment"), Command::G1 {
            x: Some(10.0), y: None, z: None, e: None, f: None,
        });
    }

    #[test]
    fn skips_blank_and_comment_only_lines() {
        let parsed = parse_lines("\n; just a comment\n  \nG1 X10").unwrap();
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed[0].line_num, 4);
    }

    #[test]
    fn maps_unknown_codes_to_other() {
        assert_eq!(cmd("M104 S200"), Command::Other);
        assert_eq!(cmd("T0"), Command::Other);
    }

    #[test]
    fn parses_g90_g91_g92_m82_m83() {
        assert_eq!(cmd("G90"), Command::G90);
        assert_eq!(cmd("G91"), Command::G91);
        assert_eq!(cmd("G92 X0 E0"), Command::G92 {
            x: Some(0.0), y: None, z: None, e: Some(0.0),
        });
        assert_eq!(cmd("M82"), Command::M82);
        assert_eq!(cmd("M83"), Command::M83);
    }

    #[test]
    fn parses_g0_g2_g3() {
        assert_eq!(cmd("G0 X10 Y10"), Command::G0 {
            x: Some(10.0), y: Some(10.0), z: None, e: None, f: None,
        });
        assert_eq!(cmd("G2 X10 Y10 I5 J0 E0.1"), Command::G2 {
            x: Some(10.0), y: Some(10.0), i: Some(5.0), j: Some(0.0), e: Some(0.1),
        });
        assert_eq!(cmd("G3 X10 Y10 I0 J5"), Command::G3 {
            x: Some(10.0), y: Some(10.0), i: Some(0.0), j: Some(5.0), e: None,
        });
    }

    #[test]
    fn preserves_source_with_comment() {
        let parsed = parse_lines("G1 X10 ; outer wall").unwrap();
        assert_eq!(parsed[0].source, "G1 X10 ; outer wall");
    }

    #[test]
    fn returns_parse_error_with_line_number_for_malformed_number() {
        let err = parse_lines("G90\nG1 X1.2.3").unwrap_err();
        assert_eq!(err.line_num, 2);
        assert!(err.message.contains("X1.2.3"), "message was: {}", err.message);
    }
}
