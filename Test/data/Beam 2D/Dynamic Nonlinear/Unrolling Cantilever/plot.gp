set grid
set key above

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"
set style line 3 linecolor rgb "#008000"

set multiplot layout 1, 2
set xlabel "t (s)"
set ylabel "energy / initial energy"
plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever/data.txt' using ($1) : ($2) with lines linestyle 1 title 'internal',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever/data.txt' using ($1) : ($3) with lines linestyle 2 title 'kinetic',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever/data.txt' using ($1) : ($2 + $3) with lines linestyle 3 title 'total'
set size ratio -1
set xlabel "x (m)"
set ylabel "y (m)"
plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever/data.txt' using ($4) : ($5) with lines linestyle 1 title 'path of the tip'