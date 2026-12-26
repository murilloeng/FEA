set grid
set key above
set multiplot layout 2, 1
set xlabel "t (s)"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/reference-stable.dat' every 20 using ($1) : ($2) with points linestyle 1 pointtype 7 title 'u (m) - Reference (stable)',\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/reference-stable.dat' every 20 using ($1) : ($3) with points linestyle 2 pointtype 7 title 'v (m) - Reference (stable)',\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/stable.txt' using ($7) : ($1) with lines linestyle 1 title 'u (m) - Numeric (stable)',\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/stable.txt' using ($7) : ($4) with lines linestyle 2 title 'v (m) - Numeric (stable)'

plot\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/reference-unstable.dat' every 20 using ($1) : ($2) with points linestyle 1 pointtype 7 title 'u (m) - Reference (unstable)',\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/reference-unstable.dat' every 20 using ($1) : ($3) with points linestyle 2 pointtype 7 title 'v (m) - Reference (unstable)',\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/unstable.txt' using ($7) : ($1) with lines linestyle 1 title 'u (m) - Numeric (unstable)',\
	'Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/unstable.txt' using ($7) : ($4) with lines linestyle 2 title 'v (m) - Numeric (unstable)'