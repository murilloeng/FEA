set grid
set key above
set xlabel "t"
set ylabel "u"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#00aa00"

plot\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/reference.dat' every 5 using ($1) : ($2) with points linestyle 1 pointtype 7 title 'u_1 - Euler equations',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/reference.dat' every 5 using ($1) : ($3) with points linestyle 2 pointtype 7 title 'u_2 - Euler equations',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/reference.dat' every 5 using ($1) : ($4) with points linestyle 3 pointtype 7 title 'u_3 - Euler equations',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/data.txt' using ($10) : ($1) with lines linestyle 1 title 'u_1 - Numeric',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/data.txt' using ($10) : ($4) with lines linestyle 2 title 'u_2 - Numeric',\
	'Test/data/Rigid 3D/Dynamic Nonlinear/Spinning Pendulum/data.txt' using ($10) : ($7) with lines linestyle 3 title 'u_3 - Numeric'