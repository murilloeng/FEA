L = 1.00e+00
d = 1.00e-02
a = 1.00e-04
E = 2.10e+11
r = 7.85e+03
k = pi / L
w = k * k * sqrt(E * d * d / 12 / r / (1 + d * d / 12 * k * k))

set grid
set key above
set xlabel "t w / (2 pi)"
set ylabel "v / a"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Parametric Resonance/reference.dat' every 10 using ($1) : ($2) with points linestyle 1 pointtype 7 title 's = 1.5 - Reference',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Parametric Resonance/reference.dat' every 10 using ($1) : ($3) with points linestyle 2 pointtype 7 title 's = 2.0 - Reference',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Parametric Resonance/stable.txt' using ($4 * w / 2 / pi) : ($1 / a) with lines linestyle 1 title 's = 1.5 - Numeric',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Parametric Resonance/unstable.txt' using ($4 * w / 2 / pi) : ($1 / a) with lines linestyle 2 title 's = 2.0 - Numeric'