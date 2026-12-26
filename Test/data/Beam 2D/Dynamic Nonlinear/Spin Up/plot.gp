set grid
set key above
set xlabel "t (s)"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

set multiplot layout 2, 1
plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/reference.dat' every 20 using ($1) : ($2) with points linestyle 1 pointtype 7 title 'u (m) - Reference',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/data.txt' using ($1) : ($2) with lines linestyle 1 title 'u (m) - Numeric'
plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/reference.dat' every 20 using ($1) : ($3) with points linestyle 2 pointtype 7 title 'v (m) - Reference',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/data.txt' using ($1) : ($3) with lines linestyle 2 title 'v (m) - Numeric'