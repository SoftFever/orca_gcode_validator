use std::process::ExitCode;

use clap::Parser;
use orca_gcode_validator::{report, validate, ValidatorError};

#[derive(Parser)]
#[command(version, about = "G-code overlap validator")]
struct Args {
    /// Path to the G-code file to validate
    file: std::path::PathBuf,
}

fn main() -> ExitCode {
    let args = Args::parse();

    let contents = match std::fs::read_to_string(&args.file) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Error reading {}: {}", args.file.display(), e);
            return ExitCode::from(2);
        }
    };

    match validate(&contents) {
        Ok(errors) if errors.is_empty() => {
            println!("{}", report::pass_message());
            ExitCode::from(0)
        }
        Ok(errors) => {
            print!("{}", report::format_errors(&errors));
            ExitCode::from(1)
        }
        Err(ValidatorError::Io(e)) => {
            eprintln!("IO error: {}", e);
            ExitCode::from(2)
        }
        Err(ValidatorError::Parse(e)) => {
            eprintln!("Parse error at line {}: {}", e.line_num, e.message);
            ExitCode::from(2)
        }
    }
}
