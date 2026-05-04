# Orca G-code Validator

A vibe coded native gcode validator.

Orca G-code Validator is a Rust command-line tool for checking 3D-printer G-code files for overlapping extruding toolpaths. It loads a full G-code file, tracks printer position and motion modes, extracts extruding `G1` paths, and reports same-layer path overlaps that exceed the configured overlap threshold.

The validator ignores overlaps that involve non-extruding travel moves. If validation passes, it prints `Pass` and exits with code `0`. If overlapping extrusions are found, it prints the conflicting line pairs and exits with code `1`.

## Build

Build a debug binary:

```
cargo build
```

The debug executable is written to:

```
target/debug/orca_gcode_validator
```

On Windows, the executable has the `.exe` suffix.

Build an optimized release binary:

```
cargo build --release
```

The release executable is written to:

```
target/release/orca_gcode_validator
```

On Windows, the executable has the `.exe` suffix.

## Test

Run the full test suite:

```
cargo test
```

## Usage

Validate a G-code file:

```
cargo run -- sample.gcode
```

Or run a release binary directly after building:

```
target/release/orca_gcode_validator sample.gcode
```
