set grid
set key above
set xlabel "t (s)"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

set multiplot layout 2, 1
plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/published.dat' every 3 using ($1) : ($2) with points linestyle 1 pointtype 7 title 'v (m) - Chhang et al.',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/data.txt' using ($1) : ($2) with lines linestyle 1 title 'v (m) - Numeric'
plot\
	x < 0.15 ? 1 / 0 : 2.9315e+07 with points linestyle 2 pointtype 7 title 'energy (J) - Chhang et al.',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/data.txt' using ($1) : ($3) with lines linestyle 2 title 'energy (J) - Numeric'