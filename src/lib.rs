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

pub fn validate(_input: &str) -> Result<Vec<OverlapError>, ValidatorError> {
    Ok(Vec::new())
}
