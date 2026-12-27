set grid
set key above
set xlabel "t"
set ylabel "u_3"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/published-elbow.dat' using ($1) : ($2) with points linestyle 1 pointtype 7 title 'elbow - Simo and Vu-Quoc (1986)',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/published-tip.dat' using ($1) : ($2) with points linestyle 2 pointtype 7 title 'tip - Simo and Vu-Quoc (1986)',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/data.txt' using ($7) : ($1) with lines linestyle 1 title 'elbow - Numeric',\
	'Test/data/Beam 3D/Dynamic Nonlinear/Right Angle Cantilever/data.txt' using ($7) : ($4) with lines linestyle 2 title 'tip - Numeric'