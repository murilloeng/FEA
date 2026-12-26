set grid
set key above
set xlabel "t (s)"
set ylabel "v (m)"

set style line 1 linecolor rgb "#ff0000"
set style line 2 linecolor rgb "#0000ff"

plot\
	'Test/data/Truss 2D/Dynamic Nonlinear/von Mises Snap Through/reference.dat' every 50 using ($1) : ($2) with points linestyle 1 pointtype 7 title '0.95 P_c - Reference',\
	'Test/data/Truss 2D/Dynamic Nonlinear/von Mises Snap Through/reference.dat' every 50 using ($1) : ($3) with points linestyle 2 pointtype 7 title '1.05 P_c - Reference',\
	'Test/data/Truss 2D/Dynamic Nonlinear/von Mises Snap Through/Below.txt' using ($4) : ($1) with lines linestyle 1 title '0.95 P_c - Numeric',\
	'Test/data/Truss 2D/Dynamic Nonlinear/von Mises Snap Through/Above.txt' using ($4) : ($1) with lines linestyle 2 title '1.05 P_c - Numeric'