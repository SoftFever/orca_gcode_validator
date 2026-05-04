# G-code Overlap Validator Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a Rust CLI binary that loads a G-code file, detects pairs of extruding G1 (and G2/G3) paths whose 2D paths overlap on the same Z layer, and reports them with line-numbered output and a Unix exit code.

**Architecture:** Five-layer pipeline — `parser` (text → `Command`s) → `machine` (state-tracking → `ExtrudingMove`s) → `index` (R-tree spatial query) → `lib::validate` (orchestration) → `main`/`report` (CLI + formatting). Each layer is a focused module with unit tests. Spec: [docs/superpowers/specs/2026-05-03-gcode-validator-design.md](../specs/2026-05-03-gcode-validator-design.md).

**Tech Stack:** Rust 2021 edition. Dependencies: `clap` 4.x (CLI parsing), `rstar` 0.12 (R-tree spatial index). Standard library only otherwise.

---

## File Structure

| File | Responsibility |
|---|---|
| `Cargo.toml` | Package manifest, dependencies |
| `src/lib.rs` | Public API: `validate()`, `OverlapError`, `ValidatorError`. Re-exports module types as needed. |
| `src/parser.rs` | Pure tokenizer: `&str` → `Vec<ParsedLine>`. Defines `Command`, `ParsedLine`, `ParseError`. |
| `src/geometry.rs` | Geometry types (`Path`, `ExtrudingMove`) and pure overlap predicates (`segments_overlap`, `arcs_overlap`). FP tolerance constant `TOL`. |
| `src/machine.rs` | State machine `MachineState` + `walk()`: `&[ParsedLine]` → `Vec<ExtrudingMove>`. Owns G90/G91/M82/M83/G92 semantics. |
| `src/index.rs` | R-tree wrapper. `find_overlaps(&[ExtrudingMove]) -> Vec<(usize, usize)>`. |
| `src/report.rs` | Format `OverlapError` list as the multi-line stdout block. |
| `src/main.rs` | CLI: parse args, read file, call `validate()`, format output, set exit code. |
| `tests/integration.rs` | End-to-end tests crafted as G-code strings + sample.gcode test. |

`sample.gcode` stays at project root and is read via `env!("CARGO_MANIFEST_DIR")`.

---

## Notes on small spec adjustments

- `ExtrudingMove` carries `source: String` directly (in addition to `line_num`) so the index/lib layer doesn't need to look back into `ParsedLine`s. Single string clone per extruding move; trivial cost.
- `anyhow` from the spec's anticipated-deps list is dropped — concrete `ValidatorError` with `From` impls is enough.

---

## Task 1: Project bootstrap

**Files:**
- Create: `Cargo.toml`
- Create: `src/lib.rs`
- Create: `src/main.rs`
- Create: `.gitignore`

- [ ] **Step 1: Create `.gitignore`**

```
/target
Cargo.lock
```

(Cargo.lock is included for binaries normally, but for this task plan we keep it out so dep upgrades flow through cleanly. Optional — remove this line if you want a locked build.)

- [ ] **Step 2: Create `Cargo.toml`**

```toml
[package]
name = "orca_gcode_validator"
version = "0.1.0"
edition = "2021"

[dependencies]
clap = { version = "4", features = ["derive"] }
rstar = "0.12"

[lib]
path = "src/lib.rs"

[[bin]]
name = "orca_gcode_validator"
path = "src/main.rs"
```

- [ ] **Step 3: Create `src/lib.rs` with public types and module declarations**

```rust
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
```

- [ ] **Step 4: Create empty module stubs so the lib compiles**

`src/parser.rs`:
```rust
#[derive(Debug, Clone, PartialEq)]
pub struct ParseError {
    pub line_num: u32,
    pub message: String,
}
```

`src/geometry.rs`:
```rust
```

`src/machine.rs`:
```rust
```

`src/index.rs`:
```rust
```

`src/report.rs`:
```rust
```

- [ ] **Step 5: Create `src/main.rs` minimal stub**

```rust
fn main() {
    println!("orca_gcode_validator stub");
}
```

- [ ] **Step 6: Verify it builds**

Run: `cargo build`
Expected: builds successfully (will download `clap` and `rstar`); binary at `target/debug/orca_gcode_validator(.exe)`.

- [ ] **Step 7: Commit**

```powershell
git init
git add .gitignore Cargo.toml src/
git commit -m "feat: bootstrap rust project with module skeleton"
```

(If the directory is not yet a git repo, `git init` first. If it already is, skip the init.)

---

## Task 2: Parser module — tokenize G-code lines into `Command`s

**Files:**
- Modify: `src/parser.rs` (replace contents)

- [ ] **Step 1: Write failing tests for basic G1 parsing**

Replace `src/parser.rs` with:

```rust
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

pub fn parse_lines(_input: &str) -> Result<Vec<ParsedLine>, ParseError> {
    todo!()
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
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --lib parser::tests::parses_g1_with_all_axes`
Expected: FAIL — `not yet implemented` panic from the `todo!()`.

- [ ] **Step 3: Implement `parse_lines`**

Replace the body of `parse_lines` (and add helpers at module level):

```rust
use std::collections::HashMap;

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
    let axes = parse_axes(tokens, line_num)?;

    let command = match head.as_str() {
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
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --lib parser::tests::parses_g1_with_all_axes`
Expected: PASS.

- [ ] **Step 5: Add tests for the rest of the parser surface**

Add to `mod tests`:

```rust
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
```

- [ ] **Step 6: Run all parser tests**

Run: `cargo test --lib parser::tests`
Expected: all 10 tests PASS.

- [ ] **Step 7: Commit**

```powershell
git add src/parser.rs
git commit -m "feat: parser tokenizes G-code lines into Command enum"
```

---

## Task 3: Geometry types and segment-segment overlap predicate

**Files:**
- Modify: `src/geometry.rs` (replace contents)

- [ ] **Step 1: Write failing tests for `segments_overlap`**

Replace `src/geometry.rs` with:

```rust
pub const TOL: f64 = 1e-3;

#[derive(Debug, Clone, PartialEq)]
pub enum Path {
    Segment {
        a: [f64; 2],
        b: [f64; 2],
    },
    Arc {
        center: [f64; 2],
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        ccw: bool,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct ExtrudingMove {
    pub line_num: u32,
    pub source: String,
    pub z: f64,
    pub path: Path,
}

pub fn segments_overlap(
    _a: ([f64; 2], [f64; 2]),
    _b: ([f64; 2], [f64; 2]),
    _tol: f64,
) -> bool {
    todo!()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identical_segments_overlap() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        assert!(segments_overlap(a, a, TOL));
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --lib geometry::tests::identical_segments_overlap`
Expected: FAIL — `not yet implemented` panic.

- [ ] **Step 3: Implement `segments_overlap`**

Replace the function body:

```rust
pub fn segments_overlap(
    a: ([f64; 2], [f64; 2]),
    b: ([f64; 2], [f64; 2]),
    tol: f64,
) -> bool {
    let (a0, a1) = a;
    let (b0, b1) = b;

    // Length of segment a
    let dx = a1[0] - a0[0];
    let dy = a1[1] - a0[1];
    let len = (dx * dx + dy * dy).sqrt();
    if len < tol {
        return false; // degenerate a
    }
    let dir = [dx / len, dy / len];
    let normal = [-dir[1], dir[0]];

    // Perpendicular distance from b's endpoints to the infinite line through a
    let pd_b0 = (b0[0] - a0[0]) * normal[0] + (b0[1] - a0[1]) * normal[1];
    let pd_b1 = (b1[0] - a0[0]) * normal[0] + (b1[1] - a0[1]) * normal[1];
    if pd_b0.abs() > tol || pd_b1.abs() > tol {
        return false;
    }

    // Project both segments onto a's direction (a's start = origin)
    let pa0 = 0.0_f64;
    let pa1 = len;
    let pb0 = (b0[0] - a0[0]) * dir[0] + (b0[1] - a0[1]) * dir[1];
    let pb1 = (b1[0] - a0[0]) * dir[0] + (b1[1] - a0[1]) * dir[1];

    let (ta_lo, ta_hi) = (pa0.min(pa1), pa0.max(pa1));
    let (tb_lo, tb_hi) = (pb0.min(pb1), pb0.max(pb1));

    let lo = ta_lo.max(tb_lo);
    let hi = ta_hi.min(tb_hi);
    hi - lo > tol
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --lib geometry::tests::identical_segments_overlap`
Expected: PASS.

- [ ] **Step 5: Add the rest of the segment-overlap tests**

Add to `mod tests`:

```rust
    #[test]
    fn reversed_segment_overlaps() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([10.0, 0.0], [0.0, 0.0]);
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn endpoint_meeting_only_does_not_overlap() {
        // Two segments sharing exactly one point — typical adjacent extrusion path
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([10.0, 0.0], [20.0, 0.0]);
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn parallel_segments_far_apart_do_not_overlap() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([0.0, 1.0], [10.0, 1.0]); // 1mm offset, well above TOL
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn parallel_segments_within_tol_overlap() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([0.0, 0.0005], [10.0, 0.0005]); // 0.5 micron offset, within 1mm TOL
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn collinear_partial_overlap_detected() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([5.0, 0.0], [15.0, 0.0]); // shares X=5..10
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn collinear_with_gap_does_not_overlap() {
        let a = ([0.0, 0.0], [5.0, 0.0]);
        let b = ([5.002, 0.0], [10.0, 0.0]); // 2 micron gap, > TOL
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn crossing_segments_do_not_overlap() {
        // Two segments forming an X — they cross at one point but aren't collinear
        let a = ([0.0, 0.0], [10.0, 10.0]);
        let b = ([0.0, 10.0], [10.0, 0.0]);
        assert!(!segments_overlap(a, b, TOL));
    }

    #[test]
    fn b_contained_in_a_overlaps() {
        let a = ([0.0, 0.0], [10.0, 0.0]);
        let b = ([2.0, 0.0], [8.0, 0.0]);
        assert!(segments_overlap(a, b, TOL));
    }

    #[test]
    fn diagonal_collinear_overlap() {
        let a = ([0.0, 0.0], [10.0, 10.0]);
        let b = ([5.0, 5.0], [15.0, 15.0]);
        assert!(segments_overlap(a, b, TOL));
    }
```

- [ ] **Step 6: Run all geometry tests**

Run: `cargo test --lib geometry::tests`
Expected: all 9 tests PASS.

- [ ] **Step 7: Commit**

```powershell
git add src/geometry.rs
git commit -m "feat: geometry types and segment-segment collinear-overlap predicate"
```

---

## Task 4: Arc-arc overlap predicate

**Files:**
- Modify: `src/geometry.rs` (add `arcs_overlap` and helpers)

- [ ] **Step 1: Write failing tests for `arcs_overlap`**

Add to `src/geometry.rs` (above the `#[cfg(test)]` module):

```rust
pub fn arcs_overlap(
    _a_center: [f64; 2], _a_radius: f64, _a_start: f64, _a_end: f64, _a_ccw: bool,
    _b_center: [f64; 2], _b_radius: f64, _b_start: f64, _b_end: f64, _b_ccw: bool,
    _tol: f64,
) -> bool {
    todo!()
}
```

Add to `mod tests`:

```rust
    use std::f64::consts::PI;

    #[test]
    fn arcs_on_same_circle_with_overlapping_angles_overlap() {
        // Both quarter-circle arcs CCW on unit circle at origin
        // Arc A covers 0 -> π/2 (first quadrant)
        // Arc B covers π/4 -> 3π/4 (overlaps A from π/4 to π/2)
        assert!(arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI / 2.0, true,
            [0.0, 0.0], 1.0, PI / 4.0, 3.0 * PI / 4.0, true,
            TOL,
        ));
    }
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --lib geometry::tests::arcs_on_same_circle_with_overlapping_angles_overlap`
Expected: FAIL — `not yet implemented` panic.

- [ ] **Step 3: Implement `arcs_overlap` and helpers**

Replace the stub in `src/geometry.rs`:

```rust
pub fn arcs_overlap(
    a_center: [f64; 2], a_radius: f64, a_start: f64, a_end: f64, a_ccw: bool,
    b_center: [f64; 2], b_radius: f64, b_start: f64, b_end: f64, b_ccw: bool,
    tol: f64,
) -> bool {
    let dx = a_center[0] - b_center[0];
    let dy = a_center[1] - b_center[1];
    if (dx * dx + dy * dy).sqrt() > tol {
        return false;
    }
    if (a_radius - b_radius).abs() > tol {
        return false;
    }
    if a_radius < tol {
        return false;
    }

    let ang_tol = tol / a_radius;
    let intervals_a = arc_to_intervals(a_start, a_end, a_ccw);
    let intervals_b = arc_to_intervals(b_start, b_end, b_ccw);

    for &(a0, a1) in &intervals_a {
        for &(b0, b1) in &intervals_b {
            let lo = a0.max(b0);
            let hi = a1.min(b1);
            if hi - lo > ang_tol {
                return true;
            }
        }
    }
    false
}

/// Convert an arc (start, end, direction) to a list of CCW angle intervals on [0, 2π).
/// May return 1 or 2 intervals depending on whether the arc wraps past 0.
fn arc_to_intervals(start: f64, end: f64, ccw: bool) -> Vec<(f64, f64)> {
    let two_pi = std::f64::consts::TAU;
    let normalize = |a: f64| ((a % two_pi) + two_pi) % two_pi;
    let mut s = normalize(start);
    let mut e = normalize(end);
    if !ccw {
        std::mem::swap(&mut s, &mut e);
    }
    if (e - s).abs() < 1e-12 {
        // Degenerate (zero-sweep). Return an empty interval list — no overlap possible.
        return Vec::new();
    }
    if e > s {
        vec![(s, e)]
    } else {
        // Wraps past 0
        vec![(s, two_pi), (0.0, e)]
    }
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --lib geometry::tests::arcs_on_same_circle_with_overlapping_angles_overlap`
Expected: PASS.

- [ ] **Step 5: Add remaining arc tests**

Add to `mod tests`:

```rust
    #[test]
    fn arcs_on_same_circle_disjoint_angles_do_not_overlap() {
        // A: 0 -> π/2,  B: π -> 3π/2  — opposite sides
        assert!(!arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI / 2.0, true,
            [0.0, 0.0], 1.0, PI, 3.0 * PI / 2.0, true,
            TOL,
        ));
    }

    #[test]
    fn concentric_arcs_different_radii_do_not_overlap() {
        // Same center, different radius — different circle
        assert!(!arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI, true,
            [0.0, 0.0], 2.0, 0.0, PI, true,
            TOL,
        ));
    }

    #[test]
    fn arcs_on_different_centers_do_not_overlap() {
        assert!(!arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI, true,
            [5.0, 0.0], 1.0, 0.0, PI, true,
            TOL,
        ));
    }

    #[test]
    fn arc_overlapping_across_zero_wraparound() {
        // A: 350° -> 10° CCW (wraps past 0, covers 350-360 + 0-10)
        // B: 5° -> 15° CCW
        // Overlaps in 5° -> 10°
        let deg = PI / 180.0;
        assert!(arcs_overlap(
            [0.0, 0.0], 1.0, 350.0 * deg, 10.0 * deg, true,
            [0.0, 0.0], 1.0,   5.0 * deg, 15.0 * deg, true,
            TOL,
        ));
    }

    #[test]
    fn cw_and_ccw_arcs_covering_same_range_overlap() {
        // A: 0 -> π/2 CCW (covers first quadrant)
        // B: π/2 -> 0 CW (covers first quadrant in opposite direction)
        // They cover the same physical arc.
        assert!(arcs_overlap(
            [0.0, 0.0], 1.0, 0.0, PI / 2.0, true,
            [0.0, 0.0], 1.0, PI / 2.0, 0.0, false,
            TOL,
        ));
    }
```

- [ ] **Step 6: Run all geometry tests**

Run: `cargo test --lib geometry::tests`
Expected: all tests PASS (9 segment + 6 arc = 15 total).

- [ ] **Step 7: Commit**

```powershell
git add src/geometry.rs
git commit -m "feat: arc-arc same-circle overlap predicate with wraparound handling"
```

---

## Task 5: Machine module — walk commands into ExtrudingMoves

**Files:**
- Modify: `src/machine.rs` (replace contents)

- [ ] **Step 1: Write failing test for absolute-mode straight extrusion**

Replace `src/machine.rs` with:

```rust
use crate::geometry::{ExtrudingMove, Path, TOL};
use crate::parser::{Command, ParsedLine};

pub struct MachineState {
    pos: [f64; 3],
    e: f64,
    xyz_absolute: bool,
    e_absolute: bool,
}

impl MachineState {
    pub fn new() -> Self {
        Self {
            pos: [0.0, 0.0, 0.0],
            e: 0.0,
            xyz_absolute: true,
            e_absolute: true,
        }
    }
}

impl Default for MachineState {
    fn default() -> Self {
        Self::new()
    }
}

pub fn walk(_lines: &[ParsedLine]) -> Vec<ExtrudingMove> {
    todo!()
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
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --lib machine::tests::absolute_mode_extruding_g1_emits_segment`
Expected: FAIL — `not yet implemented` panic.

- [ ] **Step 3: Implement `walk` and helpers**

Replace the stub `walk` function with:

```rust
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
            state.e_absolute = true;
            None
        }
        Command::G91 => {
            state.xyz_absolute = false;
            state.e_absolute = false;
            None
        }
        Command::G92 { x, y, z, e } => {
            if let Some(v) = x { state.pos[0] = *v; }
            if let Some(v) = y { state.pos[1] = *v; }
            if let Some(v) = z { state.pos[2] = *v; }
            if let Some(v) = e { state.e = *v; }
            None
        }
        Command::M82 => { state.e_absolute = true; None }
        Command::M83 => { state.e_absolute = false; None }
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
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --lib machine::tests::absolute_mode_extruding_g1_emits_segment`
Expected: PASS.

- [ ] **Step 5: Add remaining machine tests**

Add to `mod tests`:

```rust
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
```

- [ ] **Step 6: Run all machine tests**

Run: `cargo test --lib machine::tests`
Expected: 10 tests PASS.

- [ ] **Step 7: Commit**

```powershell
git add src/machine.rs
git commit -m "feat: machine state walks commands into extruding moves"
```

---

## Task 6: Index module — R-tree spatial overlap query

**Files:**
- Modify: `src/index.rs` (replace contents)

- [ ] **Step 1: Write failing test for `find_overlaps`**

Replace `src/index.rs` with:

```rust
use rstar::{RTree, RTreeObject, AABB};

use crate::geometry::{arcs_overlap, segments_overlap, ExtrudingMove, Path, TOL};

pub fn find_overlaps(_moves: &[ExtrudingMove]) -> Vec<(usize, usize)> {
    todo!()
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

    #[test]
    fn detects_identical_pair() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [0.0, 0.0], [10.0, 0.0]),
        ];
        let pairs = find_overlaps(&moves);
        assert_eq!(pairs, vec![(0, 1)]);
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --lib index::tests::detects_identical_pair`
Expected: FAIL — `not yet implemented` panic.

- [ ] **Step 3: Implement `find_overlaps`**

Replace the stub:

```rust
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

fn paths_overlap(a: &Path, b: &Path) -> bool {
    match (a, b) {
        (Path::Segment { a: a0, b: a1 }, Path::Segment { a: b0, b: b1 }) => {
            segments_overlap((*a0, *a1), (*b0, *b1), TOL)
        }
        (
            Path::Arc { center: ac, radius: ar, start_angle: as_, end_angle: ae, ccw: acw },
            Path::Arc { center: bc, radius: br, start_angle: bs, end_angle: be, ccw: bcw },
        ) => arcs_overlap(*ac, *ar, *as_, *ae, *acw, *bc, *br, *bs, *be, *bcw, TOL),
        _ => false, // segment-arc never has non-zero collinear overlap
    }
}

pub fn find_overlaps(moves: &[ExtrudingMove]) -> Vec<(usize, usize)> {
    let mut tree: RTree<IndexedMove> = RTree::new();
    let mut overlaps: Vec<(usize, usize)> = Vec::new();

    for (idx, m) in moves.iter().enumerate() {
        let (min, max) = move_aabb(m, TOL);
        let envelope = AABB::from_corners(min, max);

        for candidate in tree.locate_in_envelope_intersecting(&envelope) {
            let other_idx = candidate.idx;
            let other = &moves[other_idx];
            if (m.z - other.z).abs() > TOL {
                continue;
            }
            if paths_overlap(&m.path, &other.path) {
                let lo = other_idx.min(idx);
                let hi = other_idx.max(idx);
                overlaps.push((lo, hi));
            }
        }

        tree.insert(IndexedMove { idx, min, max });
    }

    overlaps
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --lib index::tests::detects_identical_pair`
Expected: PASS.

- [ ] **Step 5: Add coverage tests**

Add to `mod tests`:

```rust
    #[test]
    fn ignores_pairs_at_different_z() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.2, [0.0, 0.0], [10.0, 0.0]), // identical XY, different Z
        ];
        assert!(find_overlaps(&moves).is_empty());
    }

    #[test]
    fn ignores_endpoint_meeting_pair() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [10.0, 0.0], [20.0, 0.0]),
        ];
        assert!(find_overlaps(&moves).is_empty());
    }

    #[test]
    fn detects_partial_collinear_overlap() {
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [5.0, 0.0], [15.0, 0.0]),
        ];
        assert_eq!(find_overlaps(&moves), vec![(0, 1)]);
    }

    #[test]
    fn pair_indices_are_sorted_low_high() {
        let moves = vec![
            seg_move(1, 0.0, [100.0, 100.0], [110.0, 100.0]), // far away — no overlap
            seg_move(2, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(3, 0.0, [0.0, 0.0], [10.0, 0.0]),         // overlaps move 2 (idx 1)
        ];
        let pairs = find_overlaps(&moves);
        assert_eq!(pairs, vec![(1, 2)]);
    }

    #[test]
    fn three_overlapping_moves_emit_three_pairs() {
        // Each pair is reported once when the second of the pair is inserted.
        let moves = vec![
            seg_move(1, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(2, 0.0, [0.0, 0.0], [10.0, 0.0]),
            seg_move(3, 0.0, [0.0, 0.0], [10.0, 0.0]),
        ];
        let mut pairs = find_overlaps(&moves);
        pairs.sort();
        assert_eq!(pairs, vec![(0, 1), (0, 2), (1, 2)]);
    }
```

- [ ] **Step 6: Run all index tests**

Run: `cargo test --lib index::tests`
Expected: 5 tests PASS.

- [ ] **Step 7: Commit**

```powershell
git add src/index.rs
git commit -m "feat: r-tree spatial index for finding overlapping extruding moves"
```

---

## Task 7: lib::validate — orchestrate parser → machine → index

**Files:**
- Modify: `src/lib.rs` (replace `validate` body, add tests)

- [ ] **Step 1: Add failing test in lib.rs**

Add to the bottom of `src/lib.rs`:

```rust
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validate_emits_one_error_for_two_identical_extrusions() {
        let input = "G90\nG1 Z0\nG1 X10 Y0 E0.5\nG92 X0 Y0\nG1 X10 Y0 E0.5\n";
        let errors = validate(input).unwrap();
        assert_eq!(errors.len(), 1);
        assert_eq!(errors[0].first_line, 3);
        assert_eq!(errors[0].second_line, 5);
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --lib tests::validate_emits_one_error_for_two_identical_extrusions`
Expected: FAIL — current stub returns empty Vec.

- [ ] **Step 3: Implement the real `validate`**

Replace the existing stub `pub fn validate(...)` in `src/lib.rs` with:

```rust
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
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --lib tests::validate_emits_one_error_for_two_identical_extrusions`
Expected: PASS.

- [ ] **Step 5: Add tests for pass case and parse-error propagation**

Add to `mod tests` in `src/lib.rs`:

```rust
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
G92 X0 Y0
G1 X10 Y0 E0.1
G92 X0 Y0
G1 X10 Y0 E0.1
";
        let errors = validate(input).unwrap();
        assert_eq!(errors.len(), 3);
        assert_eq!((errors[0].first_line, errors[0].second_line), (3, 5));
        assert_eq!((errors[1].first_line, errors[1].second_line), (3, 7));
        assert_eq!((errors[2].first_line, errors[2].second_line), (5, 7));
    }
```

- [ ] **Step 6: Run all lib tests**

Run: `cargo test --lib tests`
Expected: 4 tests PASS.

- [ ] **Step 7: Commit**

```powershell
git add src/lib.rs
git commit -m "feat: validate orchestrates parser, machine, and index"
```

---

## Task 8: Report module — format errors for stdout

**Files:**
- Modify: `src/report.rs` (replace contents)

- [ ] **Step 1: Write failing test**

Replace `src/report.rs` with:

```rust
use crate::OverlapError;

pub fn format_errors(_errors: &[OverlapError]) -> String {
    todo!()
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
            },
            OverlapError {
                first_line: 49,
                first_source: "G1 X20 Y20 E0.3".to_string(),
                second_line: 51,
                second_source: "G1 X20 Y20 E0.3".to_string(),
            },
        ];
        let s = format_errors(&errors);
        let expected = "\
Error: line 27 overlaps with line 26
  line 26: G1 X10 Y10 E0.5
  line 27: G1 X10 Y10 E0.5

Error: line 51 overlaps with line 49
  line 49: G1 X20 Y20 E0.3
  line 51: G1 X20 Y20 E0.3

2 error(s) found.
";
        assert_eq!(s, expected);
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --lib report::tests::formats_two_errors_in_expected_layout`
Expected: FAIL — `not yet implemented` panic.

- [ ] **Step 3: Implement `format_errors`**

Replace the stub:

```rust
pub fn format_errors(errors: &[OverlapError]) -> String {
    use std::fmt::Write;
    let mut s = String::new();
    for err in errors {
        writeln!(s, "Error: line {} overlaps with line {}", err.second_line, err.first_line).unwrap();
        writeln!(s, "  line {}: {}", err.first_line, err.first_source).unwrap();
        writeln!(s, "  line {}: {}", err.second_line, err.second_source).unwrap();
        writeln!(s).unwrap();
    }
    writeln!(s, "{} error(s) found.", errors.len()).unwrap();
    s
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --lib report::tests::formats_two_errors_in_expected_layout`
Expected: PASS.

- [ ] **Step 5: Add a single-error test**

Add to `mod tests`:

```rust
    #[test]
    fn formats_single_error() {
        let errors = vec![OverlapError {
            first_line: 4,
            first_source: "G1 X10 Y10 E0.5".to_string(),
            second_line: 6,
            second_source: "G1 X10 Y10 E0.5".to_string(),
        }];
        let s = format_errors(&errors);
        let expected = "\
Error: line 6 overlaps with line 4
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
```

- [ ] **Step 6: Run all report tests**

Run: `cargo test --lib report::tests`
Expected: 3 tests PASS.

- [ ] **Step 7: Commit**

```powershell
git add src/report.rs
git commit -m "feat: report module formats overlap errors for stdout"
```

---

## Task 9: main.rs — CLI wiring with clap and exit codes

**Files:**
- Modify: `src/main.rs` (replace contents)

- [ ] **Step 1: Replace `src/main.rs`**

```rust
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
```

- [ ] **Step 2: Verify it builds**

Run: `cargo build`
Expected: builds successfully, no warnings about unused items beyond what was already there.

- [ ] **Step 3: Smoke-test against a tiny inline file**

Create a temp file and run the binary. From PowerShell:

```powershell
"G90`nG1 X10 Y0 E0.1`nG92 X0 Y0`nG1 X10 Y0 E0.1`n" | Out-File -Encoding ascii tmp_overlap.gcode
cargo run -- tmp_overlap.gcode
echo "Exit: $LASTEXITCODE"
```
Expected output:
```
Error: line 4 overlaps with line 2
  line 2: G1 X10 Y0 E0.1
  line 4: G1 X10 Y0 E0.1

1 error(s) found.
Exit: 1
```

(The exact `line N` numbers depend on whether `Out-File` adds a BOM or extra blank lines. If the layout differs, that's fine for this smoke test — what matters is `Exit: 1` and the presence of one Error block.)

Then a passing case:

```powershell
"G90`nG1 X10 Y0 E0.1`n" | Out-File -Encoding ascii tmp_pass.gcode
cargo run -- tmp_pass.gcode
echo "Exit: $LASTEXITCODE"
```
Expected:
```
Pass
Exit: 0
```

Cleanup:
```powershell
Remove-Item tmp_overlap.gcode, tmp_pass.gcode
```

- [ ] **Step 4: Commit**

```powershell
git add src/main.rs
git commit -m "feat: CLI binary with clap arg parsing and unix exit codes"
```

---

## Task 10: Integration tests + sample.gcode

**Files:**
- Create: `tests/integration.rs`

- [ ] **Step 1: Create `tests/integration.rs`**

```rust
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
G92 X0 Y0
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
G92 X0 Y0
G1 X10 Y0 E0.1
";
    assert!(validate(input).unwrap().is_empty());
}

#[test]
fn reverse_retrace_is_overlap() {
    let input = "\
G90
G1 X10 Y0 E0.1
G1 X0 Y0 E0.1
";
    let errors = validate(input).unwrap();
    assert_eq!(lines_of(&errors), vec![(2, 3)]);
}

#[test]
fn partial_collinear_overlap_detected() {
    let input = "\
G90
G1 X10 Y0 E0.1
G92 X5 Y0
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
G1 X20 Y0 E0.1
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
    // Lines 14-24 of task.md: three layers, each with non-extruding traversal then extrusion.
    let input = "\
G90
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
    assert!(validate(input).unwrap().is_empty(),
        "expected no errors; got {:?}", validate(input).unwrap());
}

#[test]
fn task_conflict_example_one_error() {
    // Lines 27-32 of task.md: two identical extrusions at Z=0
    let input = "\
G90
G1 Z0
G1 X20 Y20
G1 X10 Y10 E0.5
G1 X20 Y20
G1 X10 Y10 E0.5
";
    let errors = validate(input).unwrap();
    assert_eq!(errors.len(), 1, "expected 1 error; got {:?}", errors);
    // Both extruding G1 commands: line 4 and line 6 in the snippet
    assert_eq!((errors[0].first_line, errors[0].second_line), (4, 6));
}

#[test]
fn sample_gcode_reports_exactly_one_error() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("sample.gcode");
    let contents = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("failed to read {}: {}", path.display(), e));
    let errors = validate(&contents).unwrap();
    assert_eq!(errors.len(), 1,
        "expected exactly 1 error; got {} errors:\n{:#?}",
        errors.len(), errors);
}
```

- [ ] **Step 2: Run integration tests**

Run: `cargo test --test integration`
Expected: all 11 tests PASS, including `sample_gcode_reports_exactly_one_error`.

- [ ] **Step 3: If `sample_gcode_reports_exactly_one_error` fails**

If the sample test reports a different number of errors, do NOT just relax the assertion. The task explicitly says "exactly one error." Investigate:

1. Run `cargo run --release -- sample.gcode` to see the actual errors.
2. Examine the offending line pair(s) in `sample.gcode`. The task line 35 implies one well-defined overlap exists.
3. If the validator finds extras, the typical causes are: (a) the floating-point tolerance is too loose for a particular co-linear-but-distinct path; (b) machine state isn't tracking some real-world G-code idiom in the sample.
4. If the validator finds zero, it's likely (a) `MachineState` defaults are wrong for the file's preamble, or (b) the actual overlap involves a path-type the validator silently drops.

Fix the underlying issue. Add a focused unit test that reproduces the discrepancy in isolation. Then re-run the full test suite.

- [ ] **Step 4: Run the entire test suite**

Run: `cargo test`
Expected: every test passes (parser 10 + geometry 15 + machine 10 + index 5 + lib 4 + report 3 + integration 11 = 58 total).

- [ ] **Step 5: Commit**

```powershell
git add tests/integration.rs
git commit -m "test: integration tests including sample.gcode end-to-end"
```

---

## Done

After Task 10, the validator is complete and fully tested. To use it:

```powershell
cargo build --release
.\target\release\orca_gcode_validator.exe sample.gcode
echo "Exit: $LASTEXITCODE"
```

Expected:
```
Error: line ... overlaps with line ...
  line ...: ...
  line ...: ...

1 error(s) found.
Exit: 1
```
