# G-code Overlap Validator — Design

## Goal

A Rust CLI that loads a G-code file, detects pairs of extruding G1 paths whose 2D paths overlap on the same Z layer, and reports them.

The validator passes the file iff no two extruding moves share a reportable collinear overlap at the same Z. A reportable overlap is longer than the configured minimum-overlap threshold. Extruding-vs-non-extruding and non-extruding-vs-non-extruding overlaps are ignored.

## Decisions

| Question | Decision |
|---|---|
| Overlap definition | **Collinear overlap, same Z**: two segments must lie on the same infinite line (within tolerance) and share a range longer than the minimum-overlap threshold. Endpoints merely meeting do not count. |
| Minimum overlap length | Parse the first OrcaSlicer-style `; nozzle_diameter = <value>` comment and use that value as the minimum reportable overlap length. If no valid nozzle diameter is declared, default to `0.4` mm. Overlaps at or below this threshold are treated as slicer micro-corrections and ignored. |
| G-code scope | Comprehensive: `G0`, `G1`, `G2`, `G3`, `G90`, `G91`, `G92`, `M82`, `M83`. All other codes ignored. |
| Floating-point tolerance | Fixed `1e-3` mm. Not configurable. |
| Reporting | Pair of line numbers + reproduced source line for each overlap. |
| Exit codes | `0` = pass, `1` = validation errors, `2` = IO/parse error. |
| Algorithm | R-tree spatial index (`rstar` crate) over inflated AABBs of all extruding moves. |
| Language | Rust. Single binary. |

## Architecture

```
orca_gcode_validator/
├── Cargo.toml
├── src/
│   ├── main.rs          # CLI entry: arg parsing, file read, exit code
│   ├── lib.rs           # Public API: validate(file_contents) -> Result<Vec<OverlapError>, ValidatorError>
│   ├── parser.rs        # Tokenize lines into Commands
│   ├── machine.rs       # State machine: position + modes -> Segments
│   ├── geometry.rs      # Segment, Arc, collinear-overlap predicate
│   ├── index.rs         # R-tree wrapper, overlap query
│   └── report.rs        # Format errors for stdout
└── tests/
    ├── sample.gcode     # Provided fixture
    └── integration.rs   # End-to-end tests
```

### Data flow

```
file bytes
  -> parser::parse_lines()    -> Vec<ParsedLine>
  -> machine::walk()          -> Vec<ExtrudingMove>     (only extruding moves)
  -> index::find_overlaps()   -> Vec<(usize, usize)>    (pairs of indices)
  -> report::format()         -> stdout + exit code
```

### Module responsibilities

- **`parser`** — pure tokenization. No state, no semantics. Maps each non-blank line to a `Command` enum, preserving the original 1-based line number and source text. Unrecognized G/M codes become `Command::Other`. Malformed lines (e.g. `G1 X1.2.3`) are a fatal parse error.

- **`machine`** — owns positional and modal state (`G90`/`G91`, `M82`/`M83`, current X/Y/Z/E). Walks the parsed command stream and emits one `ExtrudingMove` per command that physically extrudes plastic over a non-zero XY distance. Pure state-transition function: testable with hand-crafted command sequences.

- **`geometry`** — the FP-sensitive math. All overlap predicates live here, fully unit-tested. No I/O, no global state.

- **`index`** — wraps `rstar`. The rest of the code does not depend on R-tree details; switching to a different algorithm later only touches this file.

- **`report`** — formats errors and the final pass/fail line for stdout.

## Core data types

```rust
// parser.rs
pub enum Command {
    G0  { x: Option<f64>, y: Option<f64>, z: Option<f64>, e: Option<f64>, f: Option<f64> },
    G1  { x: Option<f64>, y: Option<f64>, z: Option<f64>, e: Option<f64>, f: Option<f64> },
    G2  { x: Option<f64>, y: Option<f64>, i: Option<f64>, j: Option<f64>, e: Option<f64> },
    G3  { x: Option<f64>, y: Option<f64>, i: Option<f64>, j: Option<f64>, e: Option<f64> },
    G90, G91,
    G92 { x: Option<f64>, y: Option<f64>, z: Option<f64>, e: Option<f64> },
    M82, M83,
    Other,
}

pub struct ParsedLine {
    pub line_num: u32,
    pub source: String,    // original line, trimmed of trailing newline only
    pub command: Command,
}

// machine.rs
pub struct MachineState {
    pos: [f64; 3],          // current X, Y, Z (always absolute internally)
    e: f64,                  // current E (always absolute internally)
    xyz_absolute: bool,      // G90 = true, G91 = false
    e_absolute: bool,        // current E interpretation mode
    e_mode_explicit: bool,   // true after M82/M83; then G90/G91 no longer alter E mode
}

// geometry.rs
pub enum Path {
    Segment { a: [f64; 2], b: [f64; 2] },
    Arc     { center: [f64; 2], radius: f64, start_angle: f64, end_angle: f64, ccw: bool },
}

pub struct ExtrudingMove {
    pub line_num: u32,
    pub z: f64,
    pub path: Path,
}

// lib.rs
pub struct OverlapError {
    pub first_line: u32,
    pub first_source: String,
    pub second_line: u32,
    pub second_source: String,
}

pub enum ValidatorError {
    Io(std::io::Error),
    Parse { line_num: u32, message: String },
}
```

### Invariants

- `MachineState` always stores positions in absolute coordinates. The current mode only affects how *incoming* commands are interpreted.
- E mode (M82/M83) is tracked separately from XYZ mode (G90/G91). Before any explicit M82/M83, G90/G91 set both XYZ and E modes. After M82/M83 appears, later G90/G91 commands only affect XYZ. OrcaSlicer commonly mixes these modes.
- An `ExtrudingMove` is emitted only when both:
  1. The move physically changes X or Y (the new XY is more than `tol` from the old XY).
  2. ΔE > 0 (positive extrusion).
- Pure Z moves and retractions (negative E without XY change) are dropped — they have no 2D path.
- A G1 with simultaneous X+Y+Z change while extruding is projected to XY and treated as a segment at the *ending* Z.
- A G1 with negative E and X/Y movement is treated as non-extruding.
- Zero-length moves are skipped.

## Overlap predicate

Two `ExtrudingMove`s produce a reportable overlap iff all hold:

1. **Same Z layer:** `|a.z - b.z| < tol`.
2. **Same path-type pair**: segment-segment or arc-arc. Segment-arc never has a non-zero collinear overlap.
3. **Same line / same circle** (within tolerance).
4. **Sharing a range longer than the minimum-overlap threshold** along that line/circle.

### Segment-segment

```rust
fn segment_overlap_length(a: &Segment, b: &Segment, tol: f64) -> Option<f64> {
    // 1. Same infinite line: both endpoints of B lie within tol of line A
    if perp_dist(a, b.a) > tol || perp_dist(a, b.b) > tol { return false; }

    // 2. Project both onto A's direction, get 1D intervals
    let ta = (project(a, a.a), project(a, a.b));   // = (0, |a|)
    let tb = (project(a, b.a), project(a, b.b));
    let (tb0, tb1) = (tb.0.min(tb.1), tb.0.max(tb.1));
    let (ta0, ta1) = (ta.0.min(ta.1), ta.0.max(ta.1));

    // 3. Return positive interval overlap length, if any
    let lo = ta0.max(tb0);
    let hi = ta1.min(tb1);
    (hi > lo).then_some(hi - lo)
}
```

The `hi - lo` overlap length is compared with the minimum-overlap threshold. This ensures endpoints merely meeting (the normal case for adjacent extrusion segments), tiny numerical overlaps, and slicer micro-corrections do **not** count as reportable overlaps.

### Arc-arc

```rust
fn arcs_overlap(a: &Arc, b: &Arc, tol: f64) -> bool {
    // Same circle: centers within tol AND radii within tol
    if dist(a.center, b.center) > tol { return false; }
    if (a.radius - b.radius).abs() > tol { return false; }

    // Same circle -> compare angular intervals on [0, 2π)
    angular_intervals_overlap(a, b, tol / a.radius)
}
```

The arc predicate returns the shared arc length. That length is compared with the same minimum-overlap threshold used for segments.

### Spatial index

Each `ExtrudingMove` is inserted into the R-tree under its **inflated AABB** in (X, Y, Z) space (each axis inflated by `tol`). Queries use the inflated AABB of the new segment. Returned candidates are then filtered by the precise predicates above.

## CLI and reporting

### CLI

```
orca_gcode_validator <path-to-gcode-file>
```

Single positional argument, no flags. Argument parsing via `clap` (derive macro) for `--help`/`--version`.

### Output — pass

```
Pass
```
Exit code `0`.

### Output — fail

One block per detected overlap, ordered by `(second_line, first_line)` ascending:

```
Error: line 27 overlaps with line 26
  line 26: G1 X10 Y10 E0.5
  line 27: G1 X10 Y10 E0.5

Error: line 51 overlaps with line 49
  line 49: G1 X20 Y20 E0.3
  line 51: G1 X20 Y20 E0.3

2 error(s) found.
```

Exit code `1` regardless of how many errors.

### Reporting rules

- Each overlapping pair reported exactly once. While walking moves in order, query the index for earlier overlapping moves and report each match with the new move as the "second line."
- Reproduced source line is trimmed of the trailing newline only — inline comments are preserved (they often contain useful context like `; outer wall`).
- Arcs (G2/G3) reported with their command verbatim — no special formatting.

### Exit codes

| Code | Meaning |
|---|---|
| `0` | Pass — no overlaps found |
| `1` | Validation errors found |
| `2` | IO error or parse error (validator could not run) |

### Error handling for malformed input

- **Unrecognized G/M codes** (`G29`, `M104`, etc.) — silently mapped to `Command::Other`. Slicer files contain hundreds of these; warning on each would drown real output.
- **Malformed G/M line** (e.g. `G1 X1.2.3`) — fatal: print `Parse error at line N: <reason>` to stderr and exit `2`.
- **File not found / IO error** — print to stderr and exit `2`.

## Testing strategy

### Unit tests (per module, `#[cfg(test)] mod tests`)

**`parser`** — round-trip strings to `Command`s:
- `G1 X10 Y10 E0.5` → `G1 { x: Some(10), y: Some(10), e: Some(0.5), .. }`
- Lowercase, varying spacing, inline comments, blank lines, comment-only lines
- Negative numbers, scientific notation, missing leading zero (`.5`)
- Unrecognized codes → `Command::Other`
- Malformed numbers → parse error with line number

**`machine`** — sequence of commands → expected segments:
- Absolute mode: `G90; G1 X10 Y0 E0.1` from origin → segment (0,0)→(10,0) at Z=0
- Relative mode: `G91; G1 X10` from (5,5) → segment (5,5)→(15,5)
- `G92` resets reported position without moving
- M82/M83 vs G90/G91: XYZ and E modes independent
- Pure Z move emits no segment
- Retraction (negative E, no XY) emits no segment
- 3D diagonal (X+Y+Z change while extruding) emits segment at the ending Z

**`geometry`** — overlap predicates:
- Identical segments → overlap
- Reversed segment (`b→a` vs `a→b`) → overlap
- Endpoint-meeting only → NO overlap
- Parallel offset by 2× tol → NO overlap
- Parallel offset by 0.5× tol → overlap
- Collinear, partial overlap → overlap
- Collinear, gap of 2× tol between → NO overlap
- Same circle, overlapping angles → overlap
- Same circle, non-overlapping angles → NO overlap
- Concentric circles, different radii → NO overlap
- Crossing segments (form an X) → NO overlap

**`index`** — small fixtures, assert query returns expected pairs.

### Integration tests (`tests/integration.rs`)

Each test crafts a small G-code string, runs `validate()`, asserts the error list:

- **Trivial pass**: 3 non-overlapping segments → `[]`
- **Trivial fail**: two segments tracing identical paths at the same Z → 1 error
- **Multi-layer**: identical XY paths at different Z → no error
- **Reverse re-trace**: segment (0,0)→(10,0) then (10,0)→(0,0), both extruding → 1 error
- **Partial collinear overlap**: (0,0)→(10,0) extruding, then (5,0)→(15,0) extruding → 1 error
- **Touching at endpoint only**: adjacent extruding segments sharing one endpoint → no error
- **Extrusion-vs-non** (task rule 2): extruding path overlapping a non-extruding traversal → no error
- **Non-extruding-vs-non-extruding** (task rule 3): two non-extruding traversals overlapping → no error
- **Task happy example** (lines 14-24 of task.md): G90/G91 mode-switching with non-extruding setup moves, three layers → no error
- **Task conflict example** (lines 27-32 of task.md): two identical (20,20)→(10,10) extruding segments at Z=0 → 1 error
- **Sample file** (`tests/sample.gcode`) → exactly 1 error (per task line 35)

### Run

```
cargo test                    # all tests
cargo test --release sample   # for the 12k-line sample fixture
```

### Out of scope

- 100MB-scale performance benchmarking. Algorithm is designed for it (R-tree, O(N log N) effective), but no perf-gating tests in v1.
- Arc fixtures against real-world slicer output — FDM slicers rarely emit G2/G3, so arcs are covered only by hand-crafted unit/integration tests.

## Dependencies

- `clap` — CLI argument parsing.
- `rstar` — R-tree spatial index.
- `anyhow` — error propagation in `main.rs`.

No other dependencies anticipated.
