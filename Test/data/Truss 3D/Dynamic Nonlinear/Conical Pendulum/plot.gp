set grid
set key above
set samples 61
set multiplot layout 2, 1

L = 1.00e+00
g = 9.81e+00
q = pi / 4
w = sqrt(3 * g / L / cos(q) / 2)

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

set xlabel "t (s)"
set xrange [0 : 4 * pi / w]
plot\
	L * sin(q) * (cos(w * x) - 1) with points linestyle 1 pointtype 7 title 'u_1 (m) - Analytic (45 degrees)',\
	L * sin(q) * sin(w * x) with points linestyle 2 pointtype 7 title 'u_2 (m) - Analytic (45 degrees)',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Conical Pendulum/45.txt' using ($7) : ($1) with lines linestyle 1 title 'u_1 (m) - Numeric (45 degrees)',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Conical Pendulum/45.txt' using ($7) : ($4) with lines linestyle 2 title 'u_2 (m) - Numeric (45 degrees)'

set xlabel "angle (degrees)"
set xrange [0 : 80]
plot\
	1 / cos(pi * x / 180) / 2 with lines linestyle 1 title 'N / (m g) - Analytic',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Conical Pendulum/forces.txt' using ($1) : ($2) with points linestyle 2 pointtype 7 title 'N / (m g) - Numeric'