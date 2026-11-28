(Coordinated XYZ clearance check: spindle stays OFF)
(Review X+30 Y+30 Z-30 mm from the current point and the return path)
(Feed 1200 mm/min, relative coordinates; no automatic start)
G21 G91 G94
M5
G1 X30 Y30 Z-30 F1200
G1 X-30 Y-30 Z30
G90
M2
