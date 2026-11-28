(SUPERVISED COMMISSIONING ONLY - SPINDLE REMAINS OFF)
(First verify each axis direction with a 0.1 mm jog.)
(Requires a valid machine reference and clear travel.)
(Starts at machine/work X0 Y0 Z0 with G54 offset zero.)
G21 G90 G17 G94 G54
G1 X1 F60
G1 X0
G1 Y1
G1 Y0
G1 Z-1
G1 Z0
M30
