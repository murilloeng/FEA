R = 5.00e-01
H = 1.00e+00
a = 5.00e-04
r = 7.85e+03
b = R / H / 2
Lh = sqrt(3) * R
Lc = sqrt(H * H + 2 * R * R * (1 - cos(1 * pi / 6)))
Ls = sqrt(H * H + 2 * R * R * (1 - cos(5 * pi / 6)))
w(s) = sqrt(3 * sqrt(3) * s / Lc / r / (3 * Lh * (b * b + 0.5) + (Lc + Ls) * (1 + b * b)))

set grid
set key above
set samples 101
set xlabel "t (s)"
set ylabel "u_3 (m)"
set xrange [0 : 6 * pi / w(200e6)]

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#008000"

plot\
	-a * R * b * sin(w(050e6) * x) with points linestyle 1 pointtype 7 title '50 MPa - Analytic',\
	-a * R * b * sin(w(100e6) * x) with points linestyle 2 pointtype 7 title '100 MPa - Analytic',\
	-a * R * b * sin(w(200e6) * x) with points linestyle 3 pointtype 7 title '200 MPa - Analytic',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tensegrity Simplex/50 MPa.txt' using ($10) : ($7) with lines linestyle 1 title '50 MPa - Numeric',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tensegrity Simplex/100 MPa.txt' using ($10) : ($7) with lines linestyle 2 title '100 MPa - Numeric',\
	'Test/data/Truss 3D/Dynamic Nonlinear/Tensegrity Simplex/200 MPa.txt' using ($10) : ($7) with lines linestyle 3 title '200 MPa - Numeric'