s = 1.00e-03
L = 1.00e+00
E = 2.10e+11
r = 7.85e+03
c = sqrt(E / r)

min(a, b) = a < b ? a : b
max(a, b) = a > b ? a : b
p(t) = t - 4 * L / c * floor(t * c / L / 4)
f(x, t) = s * c * (min(max(t - (1 * L - x) / c, 0), 2 * x / c) - min(max(t - (3 * L - x) / c, 0), 2 * x / c))

set grid
set key above
set samples 81
set xlabel "t (s)"
set ylabel "u (m)"
set xrange [0 : 8 * L / c]

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	f(L / 2, p(x)) with points linestyle 1 pointtype 7 title 'middle - Analytic',\
	f(L / 1, p(x)) with points linestyle 2 pointtype 7 title 'end - Analytic',\
	'Test/data/Truss 2D/Dynamic Linear/Axial Wave/data.txt' using ($7) : ($1) with lines linestyle 1 title 'middle - Numeric',\
	'Test/data/Truss 2D/Dynamic Linear/Axial Wave/data.txt' using ($7) : ($4) with lines linestyle 2 title 'end - Numeric'