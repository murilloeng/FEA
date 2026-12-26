set grid
set key above
set size ratio -1
set xlabel "x"
set ylabel "y"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation/figure.dat' using ($1) : ($2) with points linecolor rgb "#808080" pointtype 7 pointsize 0.4 title 'Simo and Vu-Quoc (1985), digitized',\
	'Test/data/Beam 2D/Dynamic Nonlinear/Robot Arm Rotation/shapes.txt' using ($2) : ($3) with lines linestyle 1 title 'Numeric'