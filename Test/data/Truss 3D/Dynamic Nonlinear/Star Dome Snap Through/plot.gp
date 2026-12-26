set grid
set key above
set xlabel "t"
set ylabel "u_3 (crown)"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Truss 3D/Dynamic Nonlinear/Star Dome Snap Through/reference-230.dat' every 15 using ($1) : ($2) with points linestyle 1 pointtype 7 title 'P = 230 - Reference',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Star Dome Snap Through/reference-260.dat' every 15 using ($1) : ($2) with points linestyle 2 pointtype 7 title 'P = 260 - Reference',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Star Dome Snap Through/230.txt' using ($10) : ($1) with lines linestyle 1 title 'P = 230 - Numeric',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Star Dome Snap Through/260.txt' using ($10) : ($1) with lines linestyle 2 title 'P = 260 - Numeric'