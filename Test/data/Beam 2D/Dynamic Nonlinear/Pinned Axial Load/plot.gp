set grid
set key above
set samples 401
set xlabel "P / P_c"
set ylabel "w / w_0"
set xrange [-1.1 : 1]
set yrange [0 : 1.6]

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	sqrt(1 - x) with lines linestyle 1 title 'Analytic',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Pinned Axial Load/data.txt' using ($1) : ($2) with points linestyle 2 pointtype 7 title 'Numeric'