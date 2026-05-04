implement a validator for gcode files. The validator should check for the following:
1. if two G1 paths with extrusion overlaps, it should report an error.
2. if a G1 path with extrusion overlaps with a G1 path without extrusion, it shouldn't report an error.
3. if a G1 path without extrusion overlaps with another G1 path without extrusion, it shouldn't report an error.

The validate app take a gcode file as input, and output a list of errors if there are any and return 1. If there are no errors, it should output "Pass" and return 0.

the validator should load the the whole gcode file and check for the above conditions. 
G1 paths are 2D paths defined by G1 commands in the gcode file.

Gcode files has two movement mode: relative and absolute.
Moves followed by G90 command are in absolute mode, while moves followed by G91 command are in relative mode.
e.g. below is an example of gcode file with both absolute and relative mode and no overlapping G1 paths with extrusion, so the validator should not report any error for this file:
G90 ; absolute mode
G1 Z0 ; move to Z0 in absolute mode
G1 X20 Y20 ; move to (20, 20) in absolute mode without extrusion
G1 X10 Y10 E0.5 ; move to (10, 10) with extrusion
G1 Z0.2 ; move to 0.2mm height in absolute mode
G1 X20 Y20 ; move to (20, 20) in absolute mode without extrusion
G1 X10 Y10 E0.5 ; move to (10, 10) with extrusion, this will not report an error
G91 ; relative mode
G1 Z0.2 ; move up 0.2mm in relative mode, 0.4mm height in total
G1 X20 Y20 ; move to (20, 20) in absolute mode without extrusion
G1 X10 Y10 E0.5 ; move to (10, 10) with extrusion

Below has conflicts.
G90 ; absolute mode
G1 Z0 ; move to Z0 in absolute mode
G1 X20 Y20 ; move to (20, 20) in absolute mode without extrusion
G1 X10 Y10 E0.5 ; move to (10, 10) with extrusion
G1 X20 Y20 ; move to (20, 20) in absolute mode without extrusion
G1 X10 Y10 E0.5 ; move to (10, 10) with extrusion, this will report an error because it overlaps with the previous G1 path with extrusion

Test:
test against the sample.gcode file, it should report exactly 3 errors

