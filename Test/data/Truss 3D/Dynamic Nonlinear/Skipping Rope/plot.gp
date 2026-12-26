k = 6.00e-01
D = 1.00e+00
w = 4.00e+00 * pi
a = k * D / (1 - k * k) / EllipticK(k)

set grid
set key above
set samples 91
set xlabel "t (s)"
set xrange [0 : 6 * pi / w]

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	a * (cos(w * x) - 1) with points linestyle 1 pointtype 7 title 'u_2 middle (m) - Analytic',\
	a * sin(w * x) with points linestyle 2 pointtype 7 title 'u_3 middle (m) - Analytic',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Skipping Rope/data.txt' using ($13) : ($7) with lines linestyle 1 title 'u_2 middle (m) - Numeric',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Skipping Rope/data.txt' using ($13) : ($10) with lines linestyle 2 title 'u_3 middle (m) - Numeric'