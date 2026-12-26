F0 = 2.00e+00
Tl = 5.00e-01
p(t) = t < Tl ? F0 * (t / 2 - Tl / 4 / pi * sin(2 * pi * t / Tl)) : F0 * Tl / 2

set grid
set key above
set samples 101
set xlabel "t (s)"
set xrange [0 : 2]

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#008000"
set style line 4 linecolor rgb "#ff8000"

set multiplot layout 3, 1
plot\
	p(x) with points linestyle 1 pointtype 7 title 'linear impulse (N s)',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt' using ($1) : ($2) with lines linestyle 1 title 'linear momentum (kg m / s)'
plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt' every 40 using ($1) : ($5) with points linestyle 2 pointtype 7 title 'angular impulse (N m s)',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt' using ($1) : ($3) with lines linestyle 2 title 'angular momentum (kg m^2 / s)'
plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt' every 40 using ($1) : ($6) with points linestyle 3 pointtype 7 title 'work (J)',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt' using ($1) : ($4) with lines linestyle 3 title 'kinetic + internal energy (J)',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt' using ($1) : ($7) with lines linestyle 4 title 'internal energy (J)'