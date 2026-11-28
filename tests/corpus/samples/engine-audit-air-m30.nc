(ContourCNC 1.5.1 - short air test - M30)
(Spindle OFF throughout. Review clearance before Cycle Start.)
(Relative path from your chosen start: X+30 Y+30 Z-30 mm, then return.)
(Feed 600 mm/min. One 1-second dwell and one 10-second dwell.)
(M0 pauses at the far point. Resume with Cycle Start during the test.)
G21 G17 G94
M5
G91
G4 P1
G1 X30 Y30 Z-30 F600
M0
G4 P10
G1 X-30 Y-30 Z30 F600
G90
M5
M30
(END-OF-FILE CHECK: the following small move must NOT execute.)
(It remains inside the same reviewed 30 mm envelope.)
G91
G1 X5 Y5 Z-5 F600
G90
M5
