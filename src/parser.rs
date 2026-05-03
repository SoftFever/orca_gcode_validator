#[derive(Debug, Clone, PartialEq)]
pub struct ParseError {
    pub line_num: u32,
    pub message: String,
}
