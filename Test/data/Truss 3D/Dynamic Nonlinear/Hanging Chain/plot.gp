L = 1.00e+00
a = 2.00e-02
g = 9.81e+00
z = 2.404825557695773
w = z / 2 * sqrt(g / L)
b = a * besj0(z * sqrt(0.5))

set grid
set key above
set samples 61
set xlabel "t (s)"
set xrange [0 : 6 * pi / w]

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#008000"
set style line 4 linecolor rgb "#ff8000"

plot\
	b * (cos(w * x) - 1) with points linestyle 1 pointtype 7 title 'u_1 middle (m) - Analytic',\
	b * sin(w * x) with points linestyle 2 pointtype 7 title 'u_2 middle (m) - Analytic',\
	a * (cos(w * x) - 1) with points linestyle 3 pointtype 7 title 'u_1 end (m) - Analytic',\
	a * sin(w * x) with points linestyle 4 pointtype 7 title 'u_2 end (m) - Analytic',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain/data.txt' using ($13) : ($1) with lines linestyle 1 title 'u_1 middle (m) - Numeric',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain/data.txt' using ($13) : ($4) with lines linestyle 2 title 'u_2 middle (m) - Numeric',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain/data.txt' using ($13) : ($7) with lines linestyle 3 title 'u_1 end (m) - Numeric',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain/data.txt' using ($13) : ($10) with lines linestyle 4 title 'u_2 end (m) - Numeric'