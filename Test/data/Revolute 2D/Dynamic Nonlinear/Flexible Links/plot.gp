set grid
set key above
set xlabel "x_1"
set ylabel "x_2"
set size ratio -1

set style line 1 linecolor rgb "#808080"
set style line 2 linecolor rgb "#ff0000"
set style line 3 linecolor rgb "#0000ff"
set style line 4 linecolor rgb "#00aa00"

plot\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/shapes.txt' using ($2) : ($3) with lines linestyle 1 title 'Numeric',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/published-lower.dat' using ($2) : ($3) with points linestyle 2 pointtype 7 title 'Lower end - Iura and Atluri (1995)',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/published-joint.dat' using ($2) : ($3) with points linestyle 3 pointtype 7 title 'Joint - Iura and Atluri (1995)',\
	'Test/data/Revolute 2D/Dynamic Nonlinear/Flexible Links/published-upper.dat' using ($2) : ($3) with points linestyle 4 pointtype 7 title 'Upper end - Iura and Atluri (1995)'